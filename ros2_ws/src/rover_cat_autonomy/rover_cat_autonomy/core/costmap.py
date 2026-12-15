"""Occupancy grid (log-odds) + inflated cost map for the virtual arena map."""
import math
from dataclasses import dataclass

import cv2
import numpy as np

from .arena import Rect


@dataclass
class GridSpec:
    origin_x: float
    origin_y: float
    res: float
    width: int
    height: int

    @classmethod
    def from_arena(cls, arena: Rect, res=0.05, margin=0.25):
        w = int(math.ceil((arena.x_max - arena.x_min + 2 * margin) / res))
        h = int(math.ceil((arena.y_max - arena.y_min + 2 * margin) / res))
        return cls(arena.x_min - margin, arena.y_min - margin, res, w, h)

    def world_to_cell(self, x, y):
        return (int(math.floor((x - self.origin_x) / self.res)),
                int(math.floor((y - self.origin_y) / self.res)))

    def cell_to_world(self, i, j):
        return (self.origin_x + (i + 0.5) * self.res, self.origin_y + (j + 0.5) * self.res)

    def in_bounds(self, i, j):
        return 0 <= i < self.width and 0 <= j < self.height

    def cells_of(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        ii = np.floor((xy[:, 0] - self.origin_x) / self.res).astype(np.int64)
        jj = np.floor((xy[:, 1] - self.origin_y) / self.res).astype(np.int64)
        ok = (ii >= 0) & (ii < self.width) & (jj >= 0) & (jj < self.height)
        return ii[ok], jj[ok]

    def centers(self):
        jj, ii = np.mgrid[0:self.height, 0:self.width]
        return self.origin_x + (ii + 0.5) * self.res, self.origin_y + (jj + 0.5) * self.res


class OccupancyGrid:
    """Log-odds grid. Only camera observations change it - nothing is pre-loaded."""

    def __init__(self, spec: GridSpec, arena: Rect, l_hit=0.9, l_free=-0.35, l_min=-2.0,
                 l_max=4.0, occ_thresh=1.2, free_thresh=-0.3):
        self.spec = spec
        self.arena = arena
        self.L = np.zeros((spec.height, spec.width), np.float32)
        self.seen = np.zeros((spec.height, spec.width), bool)
        self.l_hit, self.l_free, self.l_min, self.l_max = l_hit, l_free, l_min, l_max
        self.occ_thresh, self.free_thresh = occ_thresh, free_thresh
        xs, ys = spec.centers()
        self.outside = ~((xs > arena.x_min) & (xs < arena.x_max) & (ys > arena.y_min) & (ys < arena.y_max))
        self.version = 0

    def integrate(self, hit_xy, free_xy):
        """Each cell counts once per frame, whatever the number of points in it."""
        hi, hj = self.spec.cells_of(hit_xy) if len(hit_xy) else (np.array([], int), np.array([], int))
        fi, fj = self.spec.cells_of(free_xy) if len(free_xy) else (np.array([], int), np.array([], int))
        hit = np.zeros(self.L.shape, bool)
        hit[hj, hi] = True
        free = np.zeros(self.L.shape, bool)
        free[fj, fi] = True
        free &= ~hit
        before = self.occupied()
        self.L[hit] += self.l_hit
        self.L[free] += self.l_free
        np.clip(self.L, self.l_min, self.l_max, out=self.L)
        self.seen |= hit | free
        if np.any(before != self.occupied()):
            self.version += 1

    def occupied(self):
        return self.L > self.occ_thresh

    def to_int8(self):
        out = np.full(self.L.shape, -1, np.int8)
        out[self.seen & (self.L <= self.occ_thresh)] = 0
        out[self.L > self.occ_thresh] = 100
        return out

    @classmethod
    def from_int8(cls, spec, arena, data):
        g = cls(spec, arena)
        data = np.asarray(data, np.int8).reshape(spec.height, spec.width)
        g.seen = data >= 0
        g.L[data >= 50] = g.l_max
        g.L[(data >= 0) & (data < 50)] = g.l_min
        return g


class CostMap:
    """Distance-based inflation.

    lethal  : base_link may not be here (robot body would touch an obstacle / wall)
    cost    : 0..gain extra cost per metre, pushes paths towards open space
    The arena walls are a *virtual* geofence from the known arena size - they
    are never sensed (rule: walls may not be used for navigation sensing).
    """

    def __init__(self, spec: GridSpec, obstacle_lethal=0.42, wall_lethal=0.50,
                 inflate=1.0, gain=6.0):
        self.spec = spec
        self.obstacle_lethal = obstacle_lethal
        self.wall_lethal = wall_lethal
        self.inflate = inflate
        self.gain = gain
        self.dist_obs = None
        self.dist_wall = None
        self.cost = None
        self.lethal = None

    def _dist(self, mask):
        if not np.any(mask):
            return np.full(mask.shape, 1e3, np.float32)
        free = (~mask).astype(np.uint8)
        return cv2.distanceTransform(free, cv2.DIST_L2, 5).astype(np.float32) * self.spec.res

    def build(self, occupied, outside):
        self.dist_obs = self._dist(occupied)
        self.dist_wall = self._dist(outside)
        lethal = (self.dist_obs < self.obstacle_lethal) | (self.dist_wall < self.wall_lethal)

        def ramp(d, lr):
            c = np.clip((self.inflate - d) / max(self.inflate - lr, 1e-6), 0.0, 1.0)
            return c * c

        cost = self.gain * np.maximum(ramp(self.dist_obs, self.obstacle_lethal),
                                      0.6 * ramp(self.dist_wall, self.wall_lethal))
        self.cost = cost.astype(np.float32)
        self.lethal = lethal
        return self

    def clearance(self, x, y):
        """Distance (m) from (x,y) to the nearest sensed obstacle and to the geofence."""
        i, j = self.spec.world_to_cell(x, y)
        if not self.spec.in_bounds(i, j):
            return 0.0, 0.0
        return float(self.dist_obs[j, i]), float(self.dist_wall[j, i])

    def is_lethal(self, x, y):
        i, j = self.spec.world_to_cell(x, y)
        if not self.spec.in_bounds(i, j):
            return True
        return bool(self.lethal[j, i])

    def inflated_display(self):
        return self.lethal & ~(self.dist_obs < self.spec.res)
