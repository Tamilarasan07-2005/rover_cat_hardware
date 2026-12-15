"""Pose filter: wheel-odometry + gyro dead reckoning, corrected by ArUco fixes.

* Dead reckoning (DR): forward speed from /odom (wheel encoders), yaw rate
  from the IMU gyro when available (skid-steer wheel odometry is poor at yaw),
  otherwise from /odom.  No compass / magnetometer is used (rule).
* EKF state: base_link pose (x, y, yaw) in the arena map frame.
* Marker fixes are time-stamped with the camera image; they are moved to "now"
  with the DR motion since that stamp, so camera latency does not bias the fix.
* Not initialised until several consistent fixes agree (start-zone "lock").
"""
import bisect
import math
from collections import deque

import numpy as np

from .geometry import se2_between, se2_compose, wrap_angle


class DeadReckoning:
    """rotation_center_x: where the skid-steer chassis pivots, ahead of base_link (m).

    A skid-steer robot does not turn about base_link: the axle that carries more weight
    grips and the other one slides sideways, so the chassis pivots about a point on the
    body x-axis (rover_cat in Gazebo: the front axle, x ~ 0.41 m).  That point moves with
    the wheel speed and has no sideways velocity; base_link, behind it, swings sideways
    by -w * rotation_center_x.  Ignoring this moved base_link 0.4-0.7 m per on-the-spot
    turn without the filter noticing."""

    def __init__(self, history_s=3.0, rotation_center_x=0.0, rotation_center_y=0.0):
        self.rc_x = float(rotation_center_x)
        self.rc_y = float(rotation_center_y)
        self.pose = (0.0, 0.0, 0.0)
        self.t = None
        self.hist_t = deque()
        self.hist_p = deque()
        self.history_s = history_s
        self.gyro_z = None
        self.gyro_t = None
        # gyro yaw integrated from EVERY /imu sample (not the latest rate sampled at /odom times):
        # under CPU load /imu and /odom callbacks arrive late / bunched up, and a stale rate held
        # through a quick left-right turn put the yaw 15 deg off.  The integral cannot lose turns.
        self.gyro_yaw = 0.0
        self._gyro_yaw_used = None
        self.distance = 0.0
        # gyro bias: learnt whenever the wheels say we are standing still
        self.gyro_bias = 0.0
        self.bias_n = 0
        self._still_since = None
        self._moving_t = None

    def set_gyro(self, t, wz, max_gap=1.0):
        self._learn_bias_sample(t, wz)
        # bridge across short gaps in the stream (dropped messages under load) instead of losing the turn
        if self.gyro_t is not None and 0.0 < t - self.gyro_t < max_gap and self.gyro_z is not None:
            self.gyro_yaw += 0.5 * ((wz - self.gyro_bias) + (self.gyro_z - self.gyro_bias)) * (t - self.gyro_t)
        elif self.gyro_t is not None and t <= self.gyro_t:
            return                                   # duplicate / out-of-order sample
        else:
            self._gyro_yaw_used = None               # gap in the IMU stream: restart the hand-over
        self.gyro_z, self.gyro_t = wz, t

    def _learn_bias(self, t, v, wz_odom):
        """Track when the wheels have been standing still (from /odom)."""
        if abs(v) < 0.003 and abs(wz_odom) < 0.003:
            if self._still_since is None:
                self._still_since = t
        else:
            self._still_since = None
            self._moving_t = t

    def _learn_bias_sample(self, t, wz):
        """Learn the gyro bias from gyro samples TAKEN while the wheels stood still.

        The old code averaged the latest processed gyro value whenever /odom said "still". Under CPU
        load /imu is processed later than /odom, so the samples it averaged were often taken while
        the robot was still turning.  It learnt 0.003 rad/s (0.16 deg/s) of "bias" and the yaw drifted
        ~8 deg per excavation trip.  Now: the sample's own stamp must be inside a still period that
        started >= 0.8 s earlier (and not before the last motion), and it must look like a bias
        (< 0.02 rad/s), not a turn."""
        if self._still_since is None or t < self._still_since + 0.8:
            return
        if self._moving_t is not None and t < self._moving_t + 0.8:
            return
        if abs(wz) > 0.02:
            return
        self.bias_n = min(self.bias_n + 1, 400)
        self.gyro_bias += (wz - self.gyro_bias) / self.bias_n

    def update(self, t, v, wz_odom, gyro_timeout=1.0):
        """Integrate one odometry sample. Returns the body-frame increment."""
        if self.t is None:
            self.t = t
            self._push(t)
            return (0.0, 0.0, 0.0)
        dt = t - self.t
        if dt <= 0.0 or dt > 1.0:
            self.t = t
            return (0.0, 0.0, 0.0)
        self._learn_bias(t, v, wz_odom)
        if self.gyro_t is not None and abs(t - self.gyro_t) < gyro_timeout:
            # yaw change = what the gyro integral moved since the last odometry step (the chassis may
            # still coast when the wheels stop). A lagging IMU stream is fine: its late samples are
            # added to the integral when they arrive, so no turn is lost; only a dead one falls back.
            if self._gyro_yaw_used is None:
                self._gyro_yaw_used = self.gyro_yaw - (self.gyro_z - self.gyro_bias) * dt
            dth = self.gyro_yaw - self._gyro_yaw_used
            self._gyro_yaw_used = self.gyro_yaw
        else:
            self._gyro_yaw_used = None
            dth = wz_odom * dt
        ds = v * dt
        # exact arc integration of the rotation centre (the point that does not slide sideways)
        if abs(dth) > 1e-6:
            r = ds / dth
            dx, dy = r * math.sin(dth), r * (1.0 - math.cos(dth))
        else:
            dx, dy = ds, 0.0
        inc = (dx, dy, dth)
        if self.rc_x or self.rc_y:
            # base_link increment = (rc offset) o (rc increment) o (rc offset)^-1
            inc = se2_compose(se2_compose((self.rc_x, self.rc_y, 0.0), inc), (-self.rc_x, -self.rc_y, 0.0))
        self.pose = se2_compose(self.pose, inc)
        self.distance += abs(ds)
        self.t = t
        self._push(t)
        return inc

    def _push(self, t):
        self.hist_t.append(t)
        self.hist_p.append(self.pose)
        while self.hist_t and t - self.hist_t[0] > self.history_s:
            self.hist_t.popleft()
            self.hist_p.popleft()

    def pose_at(self, t):
        """DR pose at time t (linear interpolation in the history)."""
        if not self.hist_t:
            return None
        ts = list(self.hist_t)
        if t <= ts[0]:
            return self.hist_p[0] if t > ts[0] - 0.5 else None
        if t >= ts[-1]:
            return self.hist_p[-1]
        k = bisect.bisect_left(ts, t)
        t0, t1 = ts[k - 1], ts[k]
        p0, p1 = self.hist_p[k - 1], self.hist_p[k]
        a = (t - t0) / max(t1 - t0, 1e-9)
        return (p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]),
                wrap_angle(p0[2] + a * wrap_angle(p1[2] - p0[2])))


class PoseEKF:
    def __init__(self, k_trans=0.03, k_lat=0.02, k_rot=0.02, k_rot_per_m=0.005, k_lat_per_rad=0.03,
                 init_fixes=3, init_window_s=2.0, init_tol_xy=0.08, init_tol_yaw=math.radians(4.0),
                 gate_chi2=16.27, reset_after_rejects=8):
        self.x = None
        self.P = None
        self.k_trans, self.k_lat, self.k_rot, self.k_rot_per_m = k_trans, k_lat, k_rot, k_rot_per_m
        # turning on the spot slides base_link sideways; the pivot point is only known to a few cm
        self.k_lat_per_rad = k_lat_per_rad
        self.init_fixes, self.init_window = init_fixes, init_window_s
        self.init_tol_xy, self.init_tol_yaw = init_tol_xy, init_tol_yaw
        self.gate = gate_chi2
        self.reset_after = reset_after_rejects
        self._pending = deque()
        self.n_rejects = 0
        self.last_fix_t = None
        self.n_fixes = 0

    @property
    def initialized(self):
        return self.x is not None

    def sigmas(self):
        if self.P is None:
            return (float('inf'), float('inf'))
        w = np.linalg.eigvalsh(self.P[:2, :2])
        return (math.sqrt(max(w[-1], 0.0)), math.sqrt(max(self.P[2, 2], 0.0)))

    def predict(self, inc):
        if self.x is None:
            return
        dx, dy, dth = inc
        th = self.x[2]
        c, s = math.cos(th), math.sin(th)
        self.x = np.array(se2_compose(tuple(self.x), inc))
        F = np.array([[1, 0, -s * dx - c * dy], [0, 1, c * dx - s * dy], [0, 0, 1]])
        ds = math.hypot(dx, dy)
        # random-walk model: variance grows linearly with distance / angle travelled
        #   k_trans, k_lat [m/sqrt(m)], k_rot [rad/sqrt(rad)], k_rot_per_m [rad/sqrt(m)]
        q_body = np.diag([self.k_trans ** 2 * ds + 1e-9,
                          self.k_lat ** 2 * ds + self.k_lat_per_rad ** 2 * abs(dth) + 1e-9,
                          self.k_rot ** 2 * abs(dth) + self.k_rot_per_m ** 2 * ds + 1e-10])
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.P = F @ self.P @ F.T + G @ q_body @ G.T

    def correct(self, z, R, t, inflate_on_reject=True):
        """z = measured pose *now* (already latency-compensated). Returns status string."""
        z = np.asarray(z, dtype=float)
        if self.x is None:
            return self._try_init(z, R, t)
        y = z - self.x
        y[2] = wrap_angle(y[2])
        S = self.P + R
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return 'singular'
        d2 = float(y @ Si @ y)
        if d2 > self.gate:
            self.n_rejects += 1
            # repeated disagreement usually means *we* drifted (wheel slip, a bump):
            # grow our own uncertainty so the next consistent fixes can pull us back
            # (not for weak single-marker fixes: those are more often wrong than we are)
            if inflate_on_reject:
                self.P = self.P * 1.4
            if self.n_rejects >= self.reset_after:
                # consistently disagreeing fixes: we are lost -> re-initialise
                self.x, self.P = None, None
                self._pending.clear()
                self.n_rejects = 0
                return 'reset'
            return 'rejected'
        K = self.P @ Si
        self.x = self.x + K @ y
        self.x[2] = wrap_angle(self.x[2])
        I_K = np.eye(3) - K
        self.P = I_K @ self.P @ I_K.T + K @ R @ K.T     # Joseph form
        self.n_rejects = 0
        self.last_fix_t = t
        self.n_fixes += 1
        return 'accepted'

    def relock(self, z, R, t):
        """Jump to a pose that several consistent marker fixes agree on (we had drifted)."""
        self.x = np.array(z, dtype=float)
        self.x[2] = wrap_angle(self.x[2])
        self.P = np.array(R, dtype=float) + np.diag([0.01 ** 2, 0.01 ** 2, math.radians(0.5) ** 2])
        self.n_rejects = 0
        self.last_fix_t = t
        self.n_fixes += 1
        return 'relocked'

    def _try_init(self, z, R, t):
        self._pending.append((t, z, R))
        while self._pending and t - self._pending[0][0] > self.init_window:
            self._pending.popleft()
        if len(self._pending) < self.init_fixes:
            return 'collecting'
        zs = np.array([p[1] for p in self._pending])
        ref = zs[-1]
        dxy = np.hypot(zs[:, 0] - ref[0], zs[:, 1] - ref[1])
        dyaw = np.abs([wrap_angle(a - ref[2]) for a in zs[:, 2]])
        if np.all(dxy < self.init_tol_xy) and np.all(dyaw < self.init_tol_yaw):
            yaw = math.atan2(np.mean(np.sin(zs[:, 2])), np.mean(np.cos(zs[:, 2])))
            self.x = np.array([zs[:, 0].mean(), zs[:, 1].mean(), yaw])
            self.P = np.mean([p[2] for p in self._pending], axis=0) / len(self._pending) + \
                np.diag([0.02 ** 2, 0.02 ** 2, math.radians(1.0) ** 2])
            self._pending.clear()
            self.last_fix_t = t
            self.n_fixes += 1
            return 'initialized'
        return 'inconsistent'


class Localizer:
    """Glue: DR + EKF + latency compensation.  Times are seconds (message stamps)."""

    def __init__(self, ekf: PoseEKF = None, rotation_center_x=0.0, rotation_center_y=0.0, relock_fixes=3,
                 relock_window_s=4.0, relock_tol_xy=0.10, relock_tol_yaw=math.radians(5.0),
                 max_fix_sigma_xy=0.30, max_fix_sigma_yaw=math.radians(8.0)):
        self.dr = DeadReckoning(rotation_center_x=rotation_center_x, rotation_center_y=rotation_center_y)
        # once locked, fixes this uncertain (far / grazing single markers) are ignored: their covariance
        # is so lopsided that the update moved the pose 0.25 m along its one "precise" direction
        self.max_fix_sigma_xy, self.max_fix_sigma_yaw = max_fix_sigma_xy, max_fix_sigma_yaw
        self.ekf = ekf or PoseEKF()
        self.t = None
        # fixes the EKF gate refused, kept with the DR pose at that moment: if several of them agree
        # with each other (after moving them to "now" with DR), the filter - not the markers - is wrong
        self._rejected = deque()
        self.relock_fixes, self.relock_window = relock_fixes, relock_window_s
        self.relock_tol_xy, self.relock_tol_yaw = relock_tol_xy, relock_tol_yaw
        self.relock_max_sigma_xy, self.relock_max_sigma_yaw = 0.05, math.radians(2.0)
        self.n_relocks = 0
        self.last_fix_sigma = (None, None)

    def on_gyro(self, t, wz):
        self.dr.set_gyro(t, wz)

    def on_odom(self, t, v, wz):
        inc = self.dr.update(t, v, wz)
        self.ekf.predict(inc)
        self.t = t

    def on_fix(self, t_img, pose_meas, R):
        """Fuse a marker fix measured at image time t_img."""
        dr_img = self.dr.pose_at(t_img)
        dr_now = self.dr.pose
        if dr_img is None:
            return 'stale'
        delta = se2_between(dr_img, dr_now)          # motion since the image
        z_now = se2_compose(pose_meas, delta)
        self.last_fix_sigma = self._fix_sigmas(R)
        if self.ekf.initialized and (self.last_fix_sigma[0] > self.max_fix_sigma_xy or
                                     self.last_fix_sigma[1] > self.max_fix_sigma_yaw):
            return 'too-weak'
        strong = self.last_fix_sigma[0] <= self.relock_max_sigma_xy and self.last_fix_sigma[1] <= self.relock_max_sigma_yaw
        res = self.ekf.correct(z_now, R, t_img, inflate_on_reject=strong)
        if res == 'rejected':
            res = self._maybe_relock(t_img, z_now, R, dr_now) or res
        elif res in ('accepted', 'initialized', 'reset'):
            self._rejected.clear()
        return res

    @staticmethod
    def _fix_sigmas(R):
        R = np.asarray(R, float)
        return (math.sqrt(max(np.linalg.eigvalsh(R[:2, :2])[-1], 0.0)), math.sqrt(max(R[2, 2], 0.0)))

    def _maybe_relock(self, t, z_now, R, dr_now):
        R = np.asarray(R, float)
        # only strong fixes may overrule the filter: a lone, far, oblique marker can be off by
        # ~0.2 m / 8 deg yet repeat that error consistently frame after frame
        sxy, syaw = self._fix_sigmas(R)
        if sxy > self.relock_max_sigma_xy or syaw > self.relock_max_sigma_yaw:
            return None
        self._rejected.append((t, z_now, R, dr_now))
        while self._rejected and t - self._rejected[0][0] > self.relock_window:
            self._rejected.popleft()
        if len(self._rejected) < self.relock_fixes:
            return None
        cur = self.dr.pose
        zs = [se2_compose(z, se2_between(d, cur)) for _, z, _, d in self._rejected]   # all moved to "now"
        ref = zs[-1]
        if all(math.hypot(z[0] - ref[0], z[1] - ref[1]) < self.relock_tol_xy and
               abs(wrap_angle(z[2] - ref[2])) < self.relock_tol_yaw for z in zs):
            yaw = math.atan2(sum(math.sin(z[2]) for z in zs), sum(math.cos(z[2]) for z in zs))
            mean = (sum(z[0] for z in zs) / len(zs), sum(z[1] for z in zs) / len(zs), yaw)
            Rm = sum(r for _, _, r, _ in self._rejected) / len(self._rejected) / len(self._rejected)
            self._rejected.clear()
            self.n_relocks += 1
            return self.ekf.relock(mean, Rm, t)
        return None

    @property
    def pose(self):
        return None if self.ekf.x is None else (float(self.ekf.x[0]), float(self.ekf.x[1]),
                                                float(self.ekf.x[2]))

    @property
    def cov(self):
        return self.ekf.P

    def is_localized(self, max_sigma_xy=0.15, max_sigma_yaw=math.radians(6.0)):
        if not self.ekf.initialized:
            return False
        sxy, syaw = self.ekf.sigmas()
        return sxy < max_sigma_xy and syaw < max_sigma_yaw
