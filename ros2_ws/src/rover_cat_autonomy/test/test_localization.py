#!/usr/bin/env python3
"""Marker localisation against the generated world (no ROS, no Gazebo needed).

Renders the camera view from random robot poses in the start zone and at the
pre-dump re-localisation poses, runs the same detector + solver the
aruco_localizer node runs, and compares with ground truth.
Also checks the EKF lock-in and latency compensation.

run:  python3 test/test_localization.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from synthetic_world import load_faces, render_rgb_ss  # noqa: E402
from rover_cat_autonomy.core.arena import ArenaConfig, marker_visibility  # noqa: E402
from rover_cat_autonomy.core.geometry import make_T, rpy_to_matrix  # noqa: E402
from rover_cat_autonomy.core.aruco_solver import ArucoDetector, GroundPoseSolver  # noqa: E402
from rover_cat_autonomy.core.geometry import T_from_se2, wrap_angle, se2_compose  # noqa: E402
from rover_cat_autonomy.core.localizer import Localizer  # noqa: E402

PKG = os.path.dirname(HERE)


def degrade(rgb, rng):
    """Mild blur + sensor noise so the test is not unrealistically clean."""
    img = cv2.GaussianBlur(rgb, (3, 3), 0.6).astype(np.float32)
    img += rng.normal(0, 3.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def main():
    cfg = ArenaConfig.load(os.path.join(PKG, 'config', 'arena.yaml'))
    faces = load_faces(os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    det = ArucoDetector(cfg.dictionary)
    solver = GroundPoseSolver(cfg)
    rng = np.random.default_rng(7)

    cases = []
    # start zone, heading roughly towards the marker walls (after the search turn)
    for _ in range(16):
        x = rng.uniform(-4.0, -3.0)
        y = rng.uniform(0.95, 2.0)
        yaw = rng.uniform(math.radians(60), math.radians(210))
        cases.append(('start', (x, y, yaw)))
    # pre-dump re-localisation poses with a few degrees / cm of drift
    tx, ty = cfg.mission['reloc_look_target']
    for xd in cfg.mission['dump_x_candidates']:
        for _ in range(4):
            x = xd + rng.normal(0, 0.08)
            y = cfg.mission['pre_dump_y'] + rng.normal(0, 0.08)
            yaw = math.atan2(ty - y, tx - x) + rng.normal(0, math.radians(6))
            cases.append(('pre-dump', (x, y, yaw)))
    # returning through the obstacle zone, looking west-ish (opportunistic fixes)
    for _ in range(8):
        x = rng.uniform(-2.4, -1.0)
        y = rng.uniform(-0.8, 1.0)
        yaw = rng.uniform(math.radians(120), math.radians(180))
        cases.append(('return', (x, y, yaw)))

    stats = {}
    for kind, pose in cases:
        # real chassis is never perfectly level / at the URDF height
        dz, pitch = rng.normal(0, 0.01), math.radians(rng.normal(0, 0.7))
        T = make_T(rpy_to_matrix(0, pitch, pose[2]), [pose[0], pose[1], cfg.robot.base_height + dz]) @ cfg.T_base_optical()
        predicted = sum(marker_visibility(cfg, T, mk)[0] for mk in cfg.markers)
        rgb = degrade(render_rgb_ss(faces, cfg.color_cam, T, 2), rng)
        dets = det.detect(rgb)
        fix = solver.solve(dets)
        s = stats.setdefault(kind, {'n': 0, 'pred': 0, 'fix': 0, 'missed': 0, 'exy': [], 'eyaw': [], 'nm': [], 'd2': []})
        s['n'] += 1
        s['pred'] += predicted > 0
        if fix is None and predicted > 0:
            s['missed'] += 1
        if fix is not None:
            s['fix'] += 1
            e = np.array([fix.pose[0] - pose[0], fix.pose[1] - pose[1], wrap_angle(fix.pose[2] - pose[2])])
            s['exy'].append(math.hypot(e[0], e[1]))
            s['eyaw'].append(abs(math.degrees(e[2])))
            s['nm'].append(len(fix.ids))
            s['d2'].append(float(e @ np.linalg.inv(fix.cov) @ e))
    ok = True
    print('Marker localisation on rendered views of worlds/caterpillar_arena_aruco.sdf')
    print('(chassis height jitter 1 cm, pitch jitter 0.7 deg, blur + noise)')
    for kind, s in stats.items():
        exy = np.array(s['exy']) * 1000
        eyaw = np.array(s['eyaw'])
        d2 = np.array(s['d2'])
        print('  %-9s views %2d  predicted-visible %2d  fixes %2d  missed %d | markers/fix %.1f  '
              'xy err mean %.1f max %.1f mm  yaw err mean %.2f max %.2f deg  cov-consistent %.0f%%' %
              (kind, s['n'], s['pred'], s['fix'], s['missed'], np.mean(s['nm']) if s['nm'] else 0,
               exy.mean() if len(exy) else -1, exy.max() if len(exy) else -1,
               eyaw.mean() if len(eyaw) else -1, eyaw.max() if len(eyaw) else -1,
               100.0 * np.mean(d2 < 11.34) if len(d2) else -1))
        if kind in ('start', 'pre-dump'):
            ok &= s['missed'] == 0 and exy.max() < 50 and eyaw.max() < 1.5

    # wrong base height (sim robot sits 2 cm lower/higher than the URDF guess)
    errs = []
    for dh in (-0.02, 0.02):
        pose = (-3.15, -0.5, math.radians(110))
        T = T_from_se2(pose, cfg.robot.base_height + dh) @ cfg.T_base_optical()
        fix = solver.solve(det.detect(render_rgb_ss(faces, cfg.color_cam, T, 2)))
        errs.append(None if fix is None else math.hypot(fix.pose[0] - pose[0], fix.pose[1] - pose[1]))
    print('  base height off by +-2 cm -> xy error %s mm' % [None if e is None else round(e * 1000, 1) for e in errs])
    ok &= all(e is not None and e < 0.05 for e in errs)

    # EKF: lock-in from 3 consistent fixes, then latency compensation while driving
    loc = Localizer()
    truth = (-3.4, 1.4, math.radians(150))
    t = 0.0
    for k in range(40):           # 2 s standing still at 20 Hz odom, 15 Hz camera
        t += 0.05
        loc.on_odom(t, 0.0, 0.0)
        if k % 3 == 0 and t > 0.3:
            T = T_from_se2(truth, cfg.robot.base_height) @ cfg.T_base_optical()
            fix = solver.solve(det.detect(render_rgb_ss(faces, cfg.color_cam, T, 2)))
            if fix is not None:
                loc.on_fix(t, fix.pose, fix.cov)
    print('  EKF locked: %s  pose %s  sigma %.3f m' % (loc.is_localized(), tuple(round(v, 3) for v in loc.pose),
                                                       loc.ekf.sigmas()[0]))
    ok &= loc.is_localized()
    # drive 1 m forward; deliver a fix 0.2 s late
    v = 0.3
    t_img, pose_img = None, None
    for k in range(int(1.0 / v / 0.05)):
        t += 0.05
        truth = se2_compose(truth, (v * 0.05, 0.0, 0.0))
        loc.on_odom(t, v, 0.0)
        if k == 10:
            t_img, pose_img = t, truth
    T = T_from_se2(pose_img, cfg.robot.base_height) @ cfg.T_base_optical()
    fix = solver.solve(det.detect(render_rgb_ss(faces, cfg.color_cam, T, 2)))
    st = loc.on_fix(t_img, fix.pose, fix.cov) if fix else 'no fix'
    e = math.hypot(loc.pose[0] - truth[0], loc.pose[1] - truth[1])
    print('  late fix (%.2f s old): %s, pose error after fusion %.1f mm' % (t - t_img, st, e * 1000))
    ok &= e < 0.03
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
