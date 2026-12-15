"""Depth image -> obstacle / free observations in the arena map.

Positive obstacles (boulders) stick up out of the fitted ground plane,
negative obstacles (craters) drop below it.  Ground points mark cells free.
Points that land on or beyond the arena boundary are thrown away, so the
walls are never sensed (rule: walls may not be used for navigation sensing).
"""
import math

import numpy as np

from .arena import ArenaConfig, CameraModel


class DepthObstacleMapper:
    def __init__(self, cfg: ArenaConfig, cam: CameraModel = None, stride=4, min_range=0.45,
                 max_range=2.8, h_obstacle=0.08, h_crater=-0.06, ground_band=0.035,
                 h_max=0.9, wall_margin=0.30, fit_ground=True):
        self.cfg = cfg
        self.cam = cam or cfg.depth_cam
        self.stride = stride
        self.min_range, self.max_range = min_range, max_range
        self.h_obs, self.h_crater, self.ground_band, self.h_max = h_obstacle, h_crater, ground_band, h_max
        self.wall_margin = wall_margin
        self.fit_ground = fit_ground
        T = cfg.T_base_optical()
        self.R_bo, self.t_bo = T[:3, :3], T[:3, 3]
        self._rays = None
        self._shape = None
        self.last_plane = (-cfg.robot.base_height, 0.0, 0.0)
        self.last_stats = {}

    def _prepare(self, h, w):
        if self._shape == (h, w):
            return
        s = self.stride
        vv, uu = np.mgrid[0:h:s, 0:w:s]
        # scale intrinsics if the image size differs from the configured one
        sx, sy = w / float(self.cam.width), h / float(self.cam.height)
        fx, fy, cx, cy = self.cam.fx * sx, self.cam.fy * sy, self.cam.cx * sx, self.cam.cy * sy
        self._rays = ((uu - cx) / fx, (vv - cy) / fy)
        self._shape = (h, w)

    def to_base(self, depth):
        """Return Nx3 points in base_link for valid depth pixels."""
        h, w = depth.shape[:2]
        self._prepare(h, w)
        d = depth[::self.stride, ::self.stride]
        xn, yn = self._rays
        ok = np.isfinite(d) & (d > self.min_range) & (d < self.max_range)
        d = d[ok]
        P = np.stack([xn[ok] * d, yn[ok] * d, d], axis=1)
        return P @ self.R_bo.T + self.t_bo

    def ground_plane(self, Pb):
        a0 = -self.cfg.robot.base_height
        a, b, c = a0, 0.0, 0.0
        if not self.fit_ground:
            return a, b, c
        m = (np.abs(Pb[:, 2] - a0) < 0.10) & (Pb[:, 0] > 0.6) & (Pb[:, 0] < 3.0)
        pts = Pb[m]
        for _ in range(3):
            if len(pts) < 150:
                return self.last_plane
            A = np.stack([np.ones(len(pts)), pts[:, 0], pts[:, 1]], axis=1)
            sol, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
            res = pts[:, 2] - A @ sol
            keep = np.abs(res) < max(0.02, 2.5 * np.std(res))
            pts = pts[keep]
            a, b, c = sol
        # sanity: small tilt, height close to nominal
        if abs(b) > 0.08 or abs(c) > 0.08 or abs(a - a0) > 0.08:
            return self.last_plane
        self.last_plane = (float(a), float(b), float(c))
        return self.last_plane

    def process(self, depth, pose):
        """Returns (hit_xy, free_xy) in the map frame."""
        Pb = self.to_base(depth)
        if len(Pb) == 0:
            return np.zeros((0, 2)), np.zeros((0, 2))
        r = self.cfg.robot
        body = (Pb[:, 0] < r.front + 0.10) & (Pb[:, 0] > -r.back - 0.10) & (np.abs(Pb[:, 1]) < r.half_width + 0.10)
        Pb = Pb[~body]
        a, b, c = self.ground_plane(Pb)
        hgt = Pb[:, 2] - (a + b * Pb[:, 0] + c * Pb[:, 1])
        obst = ((hgt > self.h_obs) & (hgt < self.h_max)) | (hgt < self.h_crater)
        grnd = np.abs(hgt) < self.ground_band
        # Negative obstacles: the camera only sees the far wall / floor of a crater,
        # the near half hides behind the rim.  A ray that ends below the ground
        # must have dipped under the surface somewhere inside the pit, so every
        # point between that crossing and the return is crater too.
        crat = hgt < self.h_crater
        if np.any(crat):
            C = self.t_bo
            hc = C[2] - (a + b * C[0] + c * C[1])          # camera height above the ground plane
            P = Pb[crat]
            hp = hgt[crat]
            s0 = hc / np.maximum(hc - hp, 1e-6)             # ray parameter where it crosses the ground
            fills = [C + (s0 + (1.0 - s0) * k / 5.0)[:, None] * (P - C) for k in range(5)]
            F = np.vstack(fills)
            Pb = np.vstack([Pb, F])
            obst = np.concatenate([obst, np.ones(len(F), bool)])
            grnd = np.concatenate([grnd, np.zeros(len(F), bool)])
        x, y, th = pose
        cth, sth = math.cos(th), math.sin(th)
        mx = x + cth * Pb[:, 0] - sth * Pb[:, 1]
        my = y + sth * Pb[:, 0] + cth * Pb[:, 1]
        A = self.cfg.arena
        m = self.wall_margin
        inside = (mx > A.x_min + m) & (mx < A.x_max - m) & (my > A.y_min + m) & (my < A.y_max - m)
        hit = np.stack([mx[obst & inside], my[obst & inside]], 1)
        free = np.stack([mx[grnd & inside], my[grnd & inside]], 1)
        self.last_stats = {'points': int(len(Pb)), 'obstacle_pts': int(len(hit)), 'ground_pts': int(len(free)),
                           'ground_z': a, 'pitch_slope': b}
        return hit, free
