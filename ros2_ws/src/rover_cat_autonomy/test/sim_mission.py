#!/usr/bin/env python3
"""Closed-loop mission simulation without ROS / Gazebo.

Runs the exact core code the ROS nodes run (Localizer, GroundPoseSolver,
DepthObstacleMapper, Mission) against a simulated robot:
  * skid-steer slip: the chassis turns only 75 % of the commanded rate, so
    wheel odometry over-reports yaw (like Gazebo's DiffDrive on 4 wheels), and it
    pivots about robot.rotation_center_x (the front axle in Gazebo), not base_link
  * gyro with noise + bias, wheel odometry with noise
  * colour + depth frames rendered from worlds/caterpillar_arena_aruco.sdf
  * random start pose in the start zone (N/E/S/W facing)
The autonomy never sees the obstacle list; arena_truth.py is only used to
score collisions.

run:  python3 test/sim_mission.py [--seed 3] [--cycles 2] [--png out.png]
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from arena_truth import footprint_collides  # noqa: E402
from synthetic_world import load_faces, make_camera  # noqa: E402
from rover_cat_autonomy.core.arena import ArenaConfig, marker_visibility  # noqa: E402
from rover_cat_autonomy.core.aruco_solver import ArucoDetector, GroundPoseSolver  # noqa: E402
from rover_cat_autonomy.core.costmap import OccupancyGrid  # noqa: E402
from rover_cat_autonomy.core.depth_mapper import DepthObstacleMapper  # noqa: E402
from rover_cat_autonomy.core.geometry import T_from_se2, se2_between, se2_compose  # noqa: E402
from rover_cat_autonomy.core.localizer import Localizer  # noqa: E402
from rover_cat_autonomy.core.mission import Inputs, Mission  # noqa: E402
from rover_cat_autonomy.core.rendering import MapRenderer  # noqa: E402

PKG = os.path.dirname(HERE)


def random_start(cfg, rng, margin=0.05, swing_safe=True):
    z = cfg.zones['start']
    while True:
        yaw = rng.choice([0.0, math.pi / 2, math.pi, -math.pi / 2])
        p = (rng.uniform(z.x_min, z.x_max), rng.uniform(z.y_min, z.y_max), yaw)
        fp = cfg.robot.footprint_world(p)
        if not all(z.contains(x, y, margin) for x, y in fp):
            continue
        if swing_safe:
            rc = se2_compose(p, (cfg.robot.rotation_center_x, 0, 0))
            if not cfg.arena.contains(rc[0], rc[1], cfg.robot.swing_radius + 0.03):
                continue
        return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=3)
    ap.add_argument('--cycles', type=int, default=2)
    ap.add_argument('--tmax', type=float, default=700.0)
    ap.add_argument('--png', default='')
    ap.add_argument('--start', default='', help='x,y,yaw_deg override')
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)

    cfg = ArenaConfig.load(os.path.join(PKG, 'config', 'arena.yaml'))
    faces = load_faces(os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    color_cam = make_camera(faces, cfg.color_cam, 1.0)
    depth_scale = 0.5
    depth_cam = make_camera(faces, cfg.depth_cam, depth_scale)
    det = ArucoDetector(cfg.dictionary)
    solver = GroundPoseSolver(cfg)
    loc = Localizer(rotation_center_x=cfg.robot.rotation_center_x, rotation_center_y=cfg.robot.rotation_center_y)
    mapper = DepthObstacleMapper(cfg, stride=2)
    mission = Mission(cfg, {'max_cycles': args.cycles}, log=lambda s: print('  %7.1fs %s' % (sim_t[0], s)))
    grid = OccupancyGrid(mission.spec, cfg.arena)

    if args.start:
        x, y, yd = [float(v) for v in args.start.split(',')]
        truth = (x, y, math.radians(yd))
    else:
        truth = random_start(cfg, rng)
    print('start pose (truth): (%.2f, %.2f, %.0f deg)' % (truth[0], truth[1], math.degrees(truth[2])))

    dt = 0.05
    sim_t = [0.0]
    v_act = w_act = 0.0
    gyro_bias = 0.002
    trace, collisions, dumps, digs, loc_err = [], [], [], [], []
    last_color = last_depth = -10.0
    pending = []          # (deliver_t, kind, stamp, payload)
    visible_ids, visible_t = [], -10.0
    wall0 = time.time()
    lift_hist = []
    while sim_t[0] < args.tmax and mission.state not in ('DONE',):
        t = sim_t[0]
        # ── sensors ──
        T_cam = T_from_se2(truth, cfg.robot.base_height) @ cfg.T_base_optical()
        if t - last_color >= 0.5:
            last_color = t
            if any(marker_visibility(cfg, T_cam, mk, min_px=16)[0] for mk in cfg.markers):
                rgb, _ = color_cam.render(T_cam)
                pending.append((t + 0.10, 'color', t, rgb))
        if t - last_depth >= 1.0 / 3.0 and loc.is_localized(0.3, math.radians(10)):
            last_depth = t
            _, depth = depth_cam.render(T_cam, want_color=False)
            depth[depth > cfg.depth_cam.far] = np.inf
            pending.append((t + 0.10, 'depth', t, depth))
        for item in [p for p in pending if p[0] <= t]:
            pending.remove(item)
            _, kind, stamp, data = item
            if kind == 'color':
                dets = det.detect(data)
                if dets:
                    visible_ids, visible_t = [d[0] for d in dets], t
                fix = solver.solve(dets, prior=loc.pose)
                if fix is not None:
                    loc.on_fix(stamp, fix.pose, fix.cov)
            else:
                pose_then = loc.dr.pose_at(stamp)
                if loc.pose is not None and pose_then is not None:
                    p_img = se2_compose(loc.pose, se2_between(loc.dr.pose, pose_then))
                    hit, free = mapper.process(data, p_img)
                    grid.integrate(hit, free)
                    mission.set_occupancy(grid.occupied(), grid.version, seen_mask=grid.seen)
        # odometry (wheel speeds = commanded, i.e. no slip) + gyro (true rate)
        loc.on_gyro(t, w_act + gyro_bias + rng.normal(0, 0.004))
        # ── autonomy ──
        sx, syaw = loc.ekf.sigmas()
        inp = Inputs(t=t, pose=loc.pose, localized=loc.is_localized(), sigma_xy=sx, dr_pose=loc.dr.pose,
                     visible_ids=visible_ids if t - visible_t < 0.5 else [], last_fix_t=loc.ekf.last_fix_t)
        cmd = mission.update(inp)
        lift_hist.append(cmd.lift)
        # ── plant: accel limits + skid-steer slip ──
        v_act += np.clip(cmd.v - v_act, -2.0 * dt, 2.0 * dt)
        w_target = 0.75 * cmd.w
        w_act += np.clip(w_target - w_act, -3.0 * dt, 3.0 * dt)
        rcx, rcy = cfg.robot.rotation_center_x, cfg.robot.rotation_center_y   # the chassis pivots here
        truth = se2_compose(se2_compose(se2_compose(truth, (rcx, rcy, 0.0)), (v_act * dt, 0.0, w_act * dt)), (-rcx, -rcy, 0.0))
        sim_t[0] = t + dt
        loc.on_odom(sim_t[0], v_act * (1 + rng.normal(0, 0.01)), cmd.w)   # odom reports commanded yaw rate
        # ── scoring ──
        trace.append(truth)
        hit = footprint_collides(cfg, truth)
        if hit and (not collisions or collisions[-1][1] != hit):
            collisions.append((t, hit))
            est = loc.pose
            print('  %7.1fs COLLISION %s  truth (%.2f, %.2f, %.0f deg)  est %s  state %s' % (
                t, hit, truth[0], truth[1], math.degrees(truth[2]),
                '(%.2f, %.2f, %.0f)' % (est[0], est[1], math.degrees(est[2])) if est else None, mission.state))
        if loc.pose is not None:
            loc_err.append(math.hypot(loc.pose[0] - truth[0], loc.pose[1] - truth[1]))
        if mission.state == 'DUMP' and mission.seq and mission.seq.k >= 0 and \
                mission.seq.steps[mission.seq.k].get('name') == 'tip sand':
            b = se2_compose(truth, (0.63, 0.0, 0.0))
            if not dumps or dumps[-1][0] < t - 3.0:
                cands = cfg.mission['dump_x_candidates']
                target = (float(cands[mission.dump_idx % len(cands)]), cfg.mission['dump_y'] - 0.63)
                dumps.append((t, b, target))
        if mission.state == 'DIG' and mission.seq and mission.seq.k >= 0 and \
                mission.seq.steps[mission.seq.k].get('name') == 'curl bucket':
            b = se2_compose(truth, (0.56, 0.0, 0.0))
            if not digs or digs[-1][0] < t - 3.0:
                digs.append((t, b))

    berm = cfg.zones['berm']
    exc = cfg.zones['excavation']
    print('\nsimulated %.0f s in %.0f s wall time' % (sim_t[0], time.time() - wall0))
    print('cycles completed: %d   final state: %s' % (mission.cycle, mission.state))
    for t, b in digs:
        print('  dig  at %6.1fs bucket (%.2f, %.2f) inside excavation zone: %s' % (t, b[0], b[1], exc.contains(b[0], b[1])))
    for t, b, tg in dumps:
        print('  dump at %6.1fs bucket (%.2f, %.2f) target (%.2f, %.2f) off by %.2f m, inside berm box: %s' % (
            t, b[0], b[1], tg[0], tg[1], math.hypot(b[0] - tg[0], b[1] - tg[1]), berm.contains(b[0], b[1])))
    le = np.array(loc_err)
    print('localisation error: mean %.3f m  95%% %.3f m  max %.3f m' % (le.mean(), np.percentile(le, 95), le.max()))
    print('collisions (walls / obstacle-zone boulders & craters): %d %s' % (len(collisions), collisions))
    obs_cells = int(grid.occupied().sum())
    print('obstacle cells mapped from depth: %d' % obs_cells)

    if args.png:
        r = MapRenderer(cfg)
        img = r.base_image()
        r.draw_grid(img, mission.spec, grid.to_int8(), mission.cm.inflated_display())
        tr = np.array([(p[0], p[1]) for p in trace])
        r.draw_path(img, tr[::4], color=(0, 140, 255))
        for _, b, _ in dumps:
            cv2.circle(img, r.w2p(b[0], b[1]), 6, (0, 0, 255), -1)
        for _, b in digs:
            cv2.circle(img, r.w2p(b[0], b[1]), 6, (255, 0, 255), -1)
        r.draw_robot(img, truth, cov=loc.cov)
        r.draw_status(img, ['Closed-loop sim (no ROS): seed %d, start (%.2f, %.2f, %.0f deg)' %
                            (args.seed, trace[0][0], trace[0][1], math.degrees(trace[0][2])),
                            'orange = driven path   magenta = digs   red = dumps',
                            'dark cells = obstacles seen by the depth camera',
                            'cycles %d, collisions %d, loc err mean %.0f mm max %.0f mm' %
                            (mission.cycle, len(collisions), le.mean() * 1000, le.max() * 1000)])
        cv2.imwrite(args.png, img)
        print('wrote', args.png)
    ok = mission.cycle >= args.cycles and not collisions and \
        all(berm.contains(b[0], b[1]) and math.hypot(b[0] - tg[0], b[1] - tg[1]) < 0.25 for _, b, tg in dumps)
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
