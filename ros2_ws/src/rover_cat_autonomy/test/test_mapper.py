#!/usr/bin/env python3
"""Depth obstacle mapper with ground-truth poses: are boulders and craters found,
and is nothing invented (walls must never show up)?   run: python3 test/test_mapper.py"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from arena_truth import BOULDERS, CRATERS, truth_occupancy  # noqa: E402
from synthetic_world import load_faces, make_camera  # noqa: E402
from rover_cat_autonomy.core.arena import ArenaConfig  # noqa: E402
from rover_cat_autonomy.core.costmap import GridSpec, OccupancyGrid  # noqa: E402
from rover_cat_autonomy.core.depth_mapper import DepthObstacleMapper  # noqa: E402
from rover_cat_autonomy.core.geometry import T_from_se2  # noqa: E402

PKG = os.path.dirname(HERE)


def main():
    cfg = ArenaConfig.load(os.path.join(PKG, 'config', 'arena.yaml'))
    faces = load_faces(os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    cam = make_camera(faces, cfg.depth_cam, 1.0)
    spec = GridSpec.from_arena(cfg.arena, 0.05)
    grid = OccupancyGrid(spec, cfg.arena)
    mapper = DepthObstacleMapper(cfg)
    # drive east through the middle, then back west along the south side
    poses = [(-3.3, 1.3, -0.3), (-2.6, 1.0, 0.0), (-1.9, 0.6, 0.0), (-1.2, 0.3, 0.2), (-0.5, 0.3, 0.3),
             (0.2, 0.4, 0.0), (0.9, 0.5, 0.2), (1.4, 0.0, 0.0), (1.4, 0.0, math.pi), (0.6, -0.2, 2.6),
             (-0.2, 0.0, 3.0), (-1.6, -0.3, 3.0), (-2.4, -0.4, -2.6), (-3.1, -0.5, 2.0)]
    for p in poses:
        T = T_from_se2(p, cfg.robot.base_height) @ cfg.T_base_optical()
        for _ in range(2):        # two frames per pose (the grid needs 2 hits)
            _, depth = cam.render(T, want_color=False)
            depth[depth > cfg.depth_cam.far] = np.inf
            hit, free = mapper.process(depth, p)
            grid.integrate(hit, free)
    occ = grid.occupied()
    truth = truth_occupancy(spec)
    near_truth = cv2.dilate(truth.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)   # +-10 cm
    tp = int((occ & near_truth).sum())
    fp = int((occ & ~near_truth).sum())
    print('obstacle cells: %d, on a real boulder/crater (+-10 cm): %d, false: %d' % (occ.sum(), tp, fp))
    xs, ys = spec.centers()
    found = []
    for name, objs in (('boulder', [(b[0], b[1], b[2]) for b in BOULDERS]), ('crater', [(c[0], c[1], c[2] / 2) for c in CRATERS])):
        for x, y, r in objs:
            region = (xs - x) ** 2 + (ys - y) ** 2 <= (r + 0.1) ** 2
            seen = grid.seen[region].mean()
            hitn = int((occ & region).sum())
            found.append((name, x, y, seen, hitn))
            print('  %-7s (%5.2f, %5.2f)  area observed %3.0f%%  obstacle cells %d' % (name, x, y, 100 * seen, hitn))
    a = cfg.arena
    wall_band = ~((xs > a.x_min + 0.3) & (xs < a.x_max - 0.3) & (ys > a.y_min + 0.3) & (ys < a.y_max - 0.3))
    print('obstacle cells within 30 cm of a wall: %d (must be 0 - walls are never sensed)' % int((occ & wall_band).sum()))
    looked_at = [f for f in found if f[3] > 0.3]
    missed = [f for f in looked_at if f[4] == 0]
    ok = fp <= 0.05 * max(tp, 1) and not missed and int((occ & wall_band).sum()) == 0
    print('obstacles looked at: %d, missed: %s' % (len(looked_at), missed))
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
