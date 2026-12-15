"""Pure-pursuit path follower for the skid-steer rover (outputs v, w)."""
import math

from .geometry import wrap_angle


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PurePursuit:
    """ref_x: track the path with the body point ref_x ahead of base_link.

    Pure pursuit assumes a unicycle - a point that never slides sideways.  On the skid-steer that
    point is the rotation centre (front axle), not base_link: base_link swings sideways whenever the
    robot turns, so near a goal the bearing from base_link jumped around during every on-the-spot
    turn and the robot dithered left/right.  Paths given to it are paths of that point (the mission
    plans to the pivot point of the wanted final pose)."""

    def __init__(self, lookahead=0.45, v_max=0.30, v_min=0.06, w_max=0.6,
                 rotate_in_place_deg=55.0, k_rot=1.6, goal_tol=0.10, slow_radius=0.7, ref_x=0.0, ref_y=0.0):
        self.L = lookahead
        self.v_max, self.v_min, self.w_max = v_max, v_min, w_max
        self.rot_thresh = math.radians(rotate_in_place_deg)
        self.k_rot = k_rot
        self.goal_tol = goal_tol
        self.slow_radius = slow_radius
        self.ref_x, self.ref_y = ref_x, ref_y
        self.path = None
        self.idx = 0
        self.last_alpha = 0.0

    def set_path(self, path):
        self.path = list(path) if path else None
        self.idx = 0

    def progress_index(self):
        return self.idx

    def compute(self, pose, speed_scale=1.0):
        """Returns (v, w, done)."""
        if not self.path:
            return 0.0, 0.0, True
        x, y, th = pose
        if self.ref_x or self.ref_y:
            c, s = math.cos(th), math.sin(th)
            x, y = x + self.ref_x * c - self.ref_y * s, y + self.ref_x * s + self.ref_y * c
        n = len(self.path)
        # advance along the path (never go back)
        best, bd = self.idx, 1e9
        for k in range(self.idx, min(n, self.idx + 60)):
            d = math.hypot(self.path[k][0] - x, self.path[k][1] - y)
            if d < bd:
                best, bd = k, d
        self.idx = best
        gx, gy = self.path[-1]
        dgoal = math.hypot(gx - x, gy - y)
        if dgoal < self.goal_tol and self.idx >= n - 3:
            return 0.0, 0.0, True
        # lookahead point
        tx, ty = gx, gy
        for k in range(self.idx, n):
            if math.hypot(self.path[k][0] - x, self.path[k][1] - y) >= self.L:
                tx, ty = self.path[k]
                break
        alpha = wrap_angle(math.atan2(ty - y, tx - x) - th)
        self.last_alpha = alpha
        v_cap = self.v_max * speed_scale
        if abs(alpha) > self.rot_thresh:
            return 0.0, clamp(self.k_rot * alpha, -self.w_max, self.w_max), False
        ld = max(math.hypot(tx - x, ty - y), 1e-3)
        v = v_cap * clamp(dgoal / self.slow_radius, 0.25, 1.0) * max(math.cos(alpha), 0.3)
        v = max(v, self.v_min)
        w = 2.0 * v * math.sin(alpha) / ld
        if abs(w) > self.w_max:
            v *= self.w_max / abs(w)
            w = math.copysign(self.w_max, w)
        return v, w, False


def rotate_to(yaw, target, tol=math.radians(3.0), k=1.6, w_max=0.6, w_min=0.12):
    """In-place rotation command. Returns (w, done)."""
    e = wrap_angle(target - yaw)
    if abs(e) < tol:
        return 0.0, True
    w = clamp(k * e, -w_max, w_max)
    if abs(w) < w_min:
        w = math.copysign(w_min, w)
    return w, False
