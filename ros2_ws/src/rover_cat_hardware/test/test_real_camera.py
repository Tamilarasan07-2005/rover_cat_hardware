#!/usr/bin/env python3
"""Does the marker localisation hold up with a REAL lens?  (no ROS graph, no hardware)

Renders the start-zone / pre-dump views with the simulation's ray-caster at the real D455
colour resolution (640x480), then bends the images with D455-like lens distortion (both the
forward and the inverse Brown-Conrady model), adds blur + noise, and compares:
    no correction (what the simulation nodes would do)   vs   perception_hw's automatic correction.
run (workspace sourced):  python3 test/test_real_camera.py
"""
import math
import os
import statistics
import sys

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory

SIM = get_package_share_directory('rover_cat_autonomy')
SIM_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'rover_cat_autonomy')
sys.path.insert(0, os.path.join(SIM_SRC, 'test'))
from synthetic_world import load_faces, render_rgb_ss  # noqa: E402
from rover_cat_autonomy.core.arena import ArenaConfig, marker_visibility  # noqa: E402
from rover_cat_autonomy.core.aruco_solver import ArucoDetector, GroundPoseSolver  # noqa: E402
from rover_cat_autonomy.core.geometry import make_T, rpy_to_matrix, wrap_angle  # noqa: E402
from rover_cat_hardware.perception_hw import MODES, undistort_px  # noqa: E402

HW = get_package_share_directory('rover_cat_hardware')
D455_D = np.array([-0.055, 0.065, 0.0004, 0.0008, -0.021])   # typical D455 colour coefficients


def distort_image(img, K, D, model):
    h, w = img.shape[:2]
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
    ideal = undistort_px(np.stack([uu.ravel(), vv.ravel()], 1), K, D, model)
    mx = ideal[:, 0].reshape(h, w).astype(np.float32)
    my = ideal[:, 1].reshape(h, w).astype(np.float32)
    return cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderValue=(90, 90, 90))


def main():
    cfg = ArenaConfig.load(os.path.join(HW, 'config', 'arena_hw.yaml'))
    faces = load_faces(os.path.join(SIM, 'worlds', 'caterpillar_arena_aruco.sdf'))
    det, rng = ArucoDetector(cfg.dictionary), np.random.default_rng(3)
    K = cfg.color_cam.K
    poses = []
    while len(poses) < 24:
        if len(poses) < 16:
            p = (rng.uniform(-4.0, -3.0), rng.uniform(0.95, 2.0), rng.uniform(math.radians(60), math.radians(210)))
        else:
            x, y = rng.choice([-3.15, -3.5, -2.8]) + rng.normal(0, 0.08), -0.5 + rng.normal(0, 0.08)
            p = (x, y, math.atan2(1.5 - y, -3.9 - x) + rng.normal(0, math.radians(10)))
        T = make_T(rpy_to_matrix(0, 0, p[2]), [p[0], p[1], cfg.robot.base_height]) @ cfg.T_base_optical()
        if sum(marker_visibility(cfg, T, mk)[0] for mk in cfg.markers):
            poses.append((p, T))
    ok = True
    print('real-lens test: %d views, D = %s' % (len(poses), D455_D.tolist()))
    base = 0
    for p, T in poses:
        img = render_rgb_ss(faces, cfg.color_cam, T, 2)
        img = np.clip(cv2.GaussianBlur(img, (3, 3), 0.7) + rng.normal(0, 3.0, img.shape), 0, 255).astype(np.uint8)
        base += GroundPoseSolver(cfg).solve(det.detect(img)) is not None
    print(' perfect pinhole (Gazebo-like): fixes %d/%d' % (base, len(poses)))
    for model in ('forward', 'inverse'):
        rows = {m: {'fix': 0, 'err': [], 'rms': []} for m in MODES}
        for p, T in poses:
            img = distort_image(render_rgb_ss(faces, cfg.color_cam, T, 2), K, D455_D, model)
            img = np.clip(cv2.GaussianBlur(img, (3, 3), 0.7) + rng.normal(0, 3.0, img.shape), 0, 255).astype(np.uint8)
            dets = det.detect(img)
            for m in MODES:
                solver = GroundPoseSolver(cfg)
                fix = solver.solve([(i, undistort_px(c, K, D455_D, m)) for i, c in dets])
                if fix is not None:
                    rows[m]['fix'] += 1
                    rows[m]['err'].append(math.hypot(fix.pose[0] - p[0], fix.pose[1] - p[1]) * 1000)
                    rows[m]['rms'].append(fix.rms_px)
        print(' camera lens = %s Brown-Conrady' % model)
        for m in MODES:
            r = rows[m]
            print('   correction %-8s fixes %2d/%d  xy err mean %5.1f max %5.1f mm  median rms %.2f px' % (
                m, r['fix'], len(poses), np.mean(r['err']) if r['err'] else -1, max(r['err']) if r['err'] else -1,
                statistics.median(r['rms']) if r['rms'] else -1))
        best = min(MODES, key=lambda m: statistics.median(rows[m]['rms']) if rows[m]['rms'] else 99)
        print('   auto-select picks: %s %s' % (best, 'OK' if best == model else 'WRONG'))
        ok &= best == model and rows[model]['fix'] >= base - 2
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
