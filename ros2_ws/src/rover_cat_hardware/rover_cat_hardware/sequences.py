"""Excavation / dump automation sequences, ROS-free so they can be unit-tested.

The steps are the same as the simulation mission (rover_cat_autonomy/core/mission.py,
_start_dig and _start_dump) and use the same parameter names and default values,
so a value tuned in the simulation means the same thing here.

Differences from the simulation:
  * a bucket step finishes when its minimum time has passed AND the bucket driver
    reports that the actuator/servo has reached the target (or `bucket_timeout`
    runs out).  The real linear actuator is much slower than the Gazebo joint.
  * a drive step measures distance from /odom (wheel encoders) and holds the
    heading it had when it started (yaw from /odom = IMU gyro), exactly like the
    simulation's dead-reckoning drive step.
  * the dump does not turn to an absolute heading: in "dump automation" the
    operator lines the rover up facing the berm, then hands over control
    (rule: before the robot enters the construction zone).
"""
import math

DEFAULTS = dict(
    # same names and values as rover_cat_autonomy DEFAULTS / config/autonomy.yaml
    travel_lift=0.30, travel_tilt=0.40,
    dig_lower_lift=-0.05, dig_lower_tilt=-0.20, dig_curl_tilt=0.55, dig_raise_lift=0.30,
    dig_speed=0.08, dig_forward=0.30, dig_back_speed=0.12,
    dump_lift=0.60, dump_tilt=-0.55, dump_speed=0.10, dump_forward=0.51, dump_back_speed=0.12,
    # hardware-only
    bucket_timeout=12.0,       # s: give up waiting for the actuator to report "reached"
    heading_gain=1.5,          # rad/s per rad of heading error while driving straight
    heading_w_max=0.3,
)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def dig_steps(p):
    return [
        {'type': 'bucket', 'name': 'lower bucket', 'lift': p['dig_lower_lift'], 'tilt': p['dig_lower_tilt'], 'wait': 1.5},
        {'type': 'drive', 'name': 'push into sand', 'dist': p['dig_forward'], 'speed': p['dig_speed']},
        {'type': 'bucket', 'name': 'curl bucket', 'tilt': p['dig_curl_tilt'], 'wait': 1.2},
        # rule: the excavation mechanism must be out of the sand before going back to remote control
        {'type': 'bucket', 'name': 'lift load', 'lift': p['dig_raise_lift'], 'wait': 1.5},
        {'type': 'drive', 'name': 'back out', 'dist': -p['dig_forward'], 'speed': p['dig_back_speed']},
    ]


def dump_steps(p):
    return [
        {'type': 'drive', 'name': 'drive to berm', 'dist': p['dump_forward'], 'speed': p['dump_speed']},
        {'type': 'bucket', 'name': 'raise bucket', 'lift': p['dump_lift'], 'wait': 1.5},
        {'type': 'bucket', 'name': 'tip sand', 'tilt': p['dump_tilt'], 'wait': 2.0},
        {'type': 'bucket', 'name': 'un-tip', 'tilt': 0.0, 'wait': 1.0},
        {'type': 'drive', 'name': 'back away', 'dist': -p['dump_forward'], 'speed': p['dump_back_speed']},
        {'type': 'bucket', 'name': 'travel pose', 'lift': p['travel_lift'], 'tilt': p['travel_tilt'], 'wait': 0.8},
    ]


class StepRunner:
    """Runs a list of bucket / drive steps.

    update(t, odom_xy, odom_yaw, bucket_reached) -> (v, w, lift, tilt, done)
    """

    def __init__(self, steps, label, params, lift, tilt):
        self.steps = [dict(s) for s in steps]
        self.label = label
        self.p = params
        self.k = -1
        self.t0 = None
        self.start_xy = None
        self.start_yaw = None
        self.lift, self.tilt = lift, tilt
        self.status = '%s: starting' % label
        self.done = False

    @property
    def step_name(self):
        if 0 <= self.k < len(self.steps):
            return self.steps[self.k].get('name', self.steps[self.k]['type'])
        return 'done' if self.done else 'start'

    def _begin(self, t, xy, yaw):
        self.k += 1
        self.t0, self.start_xy, self.start_yaw = t, xy, yaw
        if self.k >= len(self.steps):
            self.done = True
            self.status = '%s: complete' % self.label
            return
        s = self.steps[self.k]
        self.status = '%s: %s' % (self.label, s.get('name', s['type']))
        if s['type'] == 'bucket':
            self.lift = s.get('lift', self.lift)
            self.tilt = s.get('tilt', self.tilt)

    def _step_finished(self, t, xy, bucket_reached):
        s = self.steps[self.k]
        el = t - self.t0
        if s['type'] == 'bucket':
            if el < s.get('wait', 0.0):
                return False
            return bucket_reached or el > self.p['bucket_timeout']
        if s['type'] == 'drive':
            d = math.hypot(xy[0] - self.start_xy[0], xy[1] - self.start_xy[1])
            timeout = abs(s['dist']) / s['speed'] * 3.0 + 3.0
            return d >= abs(s['dist']) - 0.01 or el > timeout
        return True

    def update(self, t, xy, yaw, bucket_reached=True):
        if self.done:
            return 0.0, 0.0, self.lift, self.tilt, True
        if self.k < 0 or self._step_finished(t, xy, bucket_reached):
            self._begin(t, xy, yaw)
            if self.done:
                return 0.0, 0.0, self.lift, self.tilt, True
        s = self.steps[self.k]
        v = w = 0.0
        if s['type'] == 'drive':
            v = math.copysign(s['speed'], s['dist'])
            e = wrap(self.start_yaw - yaw)
            w = clamp(self.p['heading_gain'] * e, -self.p['heading_w_max'], self.p['heading_w_max'])
        return v, w, self.lift, self.tilt, False
