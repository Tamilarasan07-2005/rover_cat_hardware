"""ArUco detection + robot pose from the known marker map.

Pose model: the robot drives on a nearly flat floor, so the camera height,
roll and pitch are *almost* known from the URDF.  A free 6-DOF PnP flips and
jitters for small, far markers; a hard 3-DOF (x, y, yaw) model is brittle
because the markers sit close to the camera height, so 2 cm of height error
or 1 deg of chassis pitch turns into >10 cm of range error.  So we solve all
6 DOF jointly over every visible corner, with soft priors that hold height,
pitch and roll near their nominal values:

    min  sum_i rho(|| project(T(x,y,yaw,dz,pitch,roll), P_i) - uv_i ||^2)
         + (dz/s_z)^2 + (pitch/s_p)^2 + (roll/s_r)^2

Initial guesses come from per-marker IPPE solutions (both ambiguity branches)
and from the filter prior; Levenberg-Marquardt with a Huber loss refines them.
Works with OpenCV 4.5 (ROS 2 Humble / Ubuntu 22.04) and OpenCV >= 4.7.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .arena import ArenaConfig, CameraModel
from .geometry import inv_T, make_T, rpy_to_matrix, se2_from_T, wrap_angle


# ── detector (OpenCV-version independent) ───────────────────────────────────
class ArucoDetector:
    def __init__(self, dict_name='DICT_4X4_50', subpix=True):
        aruco = cv2.aruco
        self.dictionary = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
        if hasattr(aruco, 'DetectorParameters_create'):
            params = aruco.DetectorParameters_create()          # OpenCV <= 4.6
        else:
            params = aruco.DetectorParameters()                  # OpenCV >= 4.7
        if subpix:
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            params.cornerRefinementWinSize = 3
        params.minMarkerPerimeterRate = 0.02     # allow ~13 px markers to be proposed
        params.polygonalApproxAccuracyRate = 0.05
        self.params = params
        self._det = aruco.ArucoDetector(self.dictionary, params) if hasattr(aruco, 'ArucoDetector') else None

    def detect(self, gray) -> List[Tuple[int, np.ndarray]]:
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_RGB2GRAY)
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                out.append((int(i), np.asarray(c, dtype=np.float64).reshape(4, 2)))
        return out


@dataclass
class PoseFix:
    pose: Tuple[float, float, float]      # base_link (x, y, yaw) in map
    cov: np.ndarray                       # 3x3
    rms_px: float
    ids: List[int]
    distances: List[float] = field(default_factory=list)
    base_height: Optional[float] = None   # estimated base_link height (calibration aid)
    pitch_deg: Optional[float] = None


class GroundPoseSolver:
    def __init__(self, cfg: ArenaConfig, cam: Optional[CameraModel] = None,
                 base_height: Optional[float] = None, max_rms_px=2.5,
                 huber_px=2.0, sigma_floor_px=0.8, cov_inflation=2.5,
                 sigma_z=0.04, sigma_pitch_deg=2.0, sigma_roll_deg=2.0):
        self.cfg = cfg
        self.cam = cam or cfg.color_cam
        self.T_bo = cfg.T_base_optical()
        self.base_h = cfg.robot.base_height if base_height is None else base_height
        self.size = cfg.marker_size
        h = 0.5 * self.size
        self.obj_sq = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
        self.max_rms = max_rms_px
        self.huber = huber_px
        self.sigma_floor = sigma_floor_px
        self.cov_inflation = cov_inflation
        self.prior_sig = np.array([sigma_z, math.radians(sigma_pitch_deg), math.radians(sigma_roll_deg)])

    # ── projection ──────────────────────────────────────────────────────
    def cam_pose(self, p):
        """p = (x, y, yaw[, dz, pitch, roll]) -> T_map_optical."""
        dz, pitch, roll = (p[3], p[4], p[5]) if len(p) > 3 else (0.0, 0.0, 0.0)
        T_map_base = make_T(rpy_to_matrix(roll, pitch, p[2]), [p[0], p[1], self.base_h + dz])
        return T_map_base @ self.T_bo

    def project(self, pose, Pw):
        T = self.cam_pose(pose)
        pc = (Pw - T[:3, 3]) @ T[:3, :3]
        z = np.maximum(pc[:, 2], 1e-3)
        u = self.cam.fx * pc[:, 0] / z + self.cam.cx
        v = self.cam.fy * pc[:, 1] / z + self.cam.cy
        uv = np.stack([u, v], axis=1)
        uv[pc[:, 2] <= 0.05] = 1e5    # behind the camera -> huge residual
        return uv

    def residuals(self, p, Pw, uv):
        """Pixel residuals followed by the 3 soft-prior residuals."""
        r_px = (self.project(p, Pw) - uv).ravel()
        return np.concatenate([r_px, np.asarray(p[3:6]) / self.prior_sig])

    def jacobian(self, p, Pw, uv, r0):
        J = np.empty((r0.size, 6))
        for k in range(6):
            q = np.array(p, dtype=float)
            q[k] += 1e-6
            J[:, k] = (self.residuals(q, Pw, uv) - r0) / 1e-6
        return J

    def _weights(self, r):
        a = np.abs(r)
        w = np.ones_like(r)
        big = a > self.huber
        w[big] = self.huber / a[big]
        w[-3:] = 1.0             # priors are never down-weighted
        return w

    def refine(self, pose0, Pw, uv, iters=25):
        p = np.zeros(6)
        p[:len(pose0)] = pose0
        r = self.residuals(p, Pw, uv)
        w = self._weights(r)
        cost = float(np.sum(w * r * r))
        lam = 1e-3
        for _ in range(iters):
            J = self.jacobian(p, Pw, uv, r)
            A = J.T @ (w[:, None] * J)
            g = J.T @ (w * r)
            try:
                dp = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), g)
            except np.linalg.LinAlgError:
                break
            q = p + dp
            q[2] = wrap_angle(q[2])
            rq = self.residuals(q, Pw, uv)
            wq = self._weights(rq)
            cq = float(np.sum(wq * rq * rq))
            if cq < cost:
                p, r, w, cost = q, rq, wq, cq
                lam = max(lam * 0.3, 1e-7)
                if np.max(np.abs(dp)) < 1e-7:
                    break
            else:
                lam *= 10.0
                if lam > 1e6:
                    break
        rms = float(np.sqrt(np.mean(r[:-3] ** 2)))
        return p, rms, r

    # ── initial guesses from single-marker IPPE ─────────────────────────
    def single_marker_candidates(self, marker, uv):
        K = self.cam.K
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
                self.obj_sq, uv.reshape(4, 1, 2), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            return []
        out = []
        T_map_marker = marker.T_map_marker()
        cam_h_nom = self.base_h + self.cfg.mount_xyz[2]
        for rv, tv in zip(rvecs, tvecs):
            R, _ = cv2.Rodrigues(rv)
            T_cm = np.eye(4)
            T_cm[:3, :3] = R
            T_cm[:3, 3] = np.asarray(tv).ravel()
            T_map_cam = T_map_marker @ inv_T(T_cm)
            T_map_base = T_map_cam @ inv_T(self.T_bo)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, T_map_base[2, 2]))))
            cam_h = float(T_map_cam[2, 3])
            plausible = tilt < 25.0 and abs(cam_h - cam_h_nom) < 0.30
            x, y, yaw = se2_from_T(T_map_base)
            # start from the level pose: IPPE pitch/roll are noisy for far markers
            out.append(((x, y, yaw, 0.0, 0.0, 0.0), plausible, cam_h, float(np.linalg.norm(T_cm[:3, 3]))))
        return out

    # ── main entry ──────────────────────────────────────────────────────
    def solve(self, detections, prior=None) -> Optional[PoseFix]:
        known = [(i, c) for i, c in detections if self.cfg.marker_by_id(i) is not None]
        if not known:
            return None
        Pw = np.vstack([self.cfg.marker_by_id(i).corners(self.size) for i, _ in known])
        uv = np.vstack([c for _, c in known])

        cands = []
        for i, c in known:
            for pose, plausible, cam_h, dist in self.single_marker_candidates(self.cfg.marker_by_id(i), c):
                if plausible:
                    cands.append(pose)
        if prior is not None:
            cands.append(tuple(prior)[:3])
        if not cands:
            return None

        best = None
        for c0 in cands:
            p, rms, r = self.refine(c0, Pw, uv)
            if best is None or rms < best[1]:
                best = (p, rms, r)
        p, rms, r = best
        if rms > self.max_rms or not np.all(np.isfinite(p)):
            return None

        J = self.jacobian(p, Pw, uv, r)
        sigma = max(rms, self.sigma_floor) * self.cov_inflation
        Wt = np.ones(r.size)
        Wt[:-3] = 1.0 / sigma ** 2      # pixel noise; priors already normalised
        try:
            cov6 = np.linalg.inv(J.T @ (Wt[:, None] * J) + 1e-12 * np.eye(6))
        except np.linalg.LinAlgError:
            return None
        cov = 0.5 * (cov6[:3, :3] + cov6[:3, :3].T)      # marginal of (x, y, yaw)
        cov[0, 0] = max(cov[0, 0], 0.01 ** 2)
        cov[1, 1] = max(cov[1, 1], 0.01 ** 2)
        cov[2, 2] = max(cov[2, 2], math.radians(0.5) ** 2)
        cam = self.cam_pose(p)[:3, 3]
        dists = [float(np.linalg.norm(self.cfg.marker_by_id(i).center - cam)) for i, _ in known]
        return PoseFix(pose=(float(p[0]), float(p[1]), float(wrap_angle(p[2]))), cov=cov, rms_px=rms,
                       ids=[i for i, _ in known], distances=dists,
                       base_height=float(self.base_h + p[3]), pitch_deg=float(math.degrees(p[4])))
