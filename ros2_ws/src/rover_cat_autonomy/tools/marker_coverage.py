#!/usr/bin/env python3
"""Marker placement analysis for the start-zone walls.

Answers three questions for a marker layout in arena.yaml:
  1. Start zone  - from every legal start pose (random position, N/E/S/W
     facing), how far must the robot turn in place before it sees a marker?
  2. Return trip - from the pre-dump poses, how many markers does the camera
     see when it looks at the marker cluster?
  3. Where in the arena can the robot get a fix at all (heat map)?

Run:  python3 tools/marker_coverage.py [--config config/arena.yaml] [--compare]
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from rover_cat_autonomy.core.arena import ArenaConfig, Marker, marker_visibility  # noqa: E402
from rover_cat_autonomy.core.geometry import T_from_se2, se2_compose, wrap_angle  # noqa: E402

CARDINALS = {'E': 0.0, 'N': math.pi / 2, 'W': math.pi, 'S': -math.pi / 2}


def camera_pose(cfg, pose):
    return T_from_se2(pose, cfg.robot.base_height) @ cfg.T_base_optical()


def visible(cfg, pose, min_px=22.0):
    T = camera_pose(cfg, pose)
    out = []
    for mk in cfg.markers:
        ok, px, d, ang = marker_visibility(cfg, T, mk, min_px=min_px)
        if ok:
            out.append((mk.id, px, d, ang))
    return out


def rotate_in_place(cfg, pose, dyaw):
    rc = se2_compose(pose, (cfg.robot.rotation_center_x, 0.0, 0.0))
    turned = (rc[0], rc[1], wrap_angle(rc[2] + dyaw))
    return se2_compose(turned, (-cfg.robot.rotation_center_x, 0.0, 0.0))


def start_poses(cfg, step=0.05, margin=0.05):
    z = cfg.zones['start']
    poses = []
    for name, yaw in CARDINALS.items():
        for x in np.arange(z.x_min, z.x_max + 1e-9, step):
            for y in np.arange(z.y_min, z.y_max + 1e-9, step):
                fp = cfg.robot.footprint_world((x, y, yaw))
                if np.all([z.contains(px, py, margin) for px, py in fp]):
                    poses.append((name, (float(x), float(y), yaw)))
    return poses


def swing_safe(cfg, pose, wall_margin=0.05):
    rc = se2_compose(pose, (cfg.robot.rotation_center_x, 0.0, 0.0))
    return cfg.arena.contains(rc[0], rc[1], cfg.robot.swing_radius + wall_margin)


def analyse_start(cfg, verbose=True):
    poses = start_poses(cfg)
    first_turn, sees_now, sees_two = [], 0, 0
    worst = (0.0, None)
    unsafe = 0
    for name, p in poses:
        if not swing_safe(cfg, p):
            unsafe += 1
        if visible(cfg, p):
            sees_now += 1
        best = None
        two = False
        for deg in range(0, 181, 5):
            for sgn in (1, -1):
                v = visible(cfg, rotate_in_place(cfg, p, sgn * math.radians(deg)))
                if v and best is None:
                    best = deg
                if len(v) >= 2:
                    two = True
            if best is not None and two:
                break
        if two:
            sees_two += 1
        first_turn.append(best if best is not None else 999)
        if best is None or best > worst[0]:
            worst = (best if best is not None else 999, (name, p))
    ft = np.array(first_turn)
    res = {
        'n_poses': len(poses),
        'see_marker_without_turning_%': 100.0 * sees_now / len(poses),
        'see_marker_within_90deg_%': 100.0 * np.mean(ft <= 90),
        'see_marker_at_all_%': 100.0 * np.mean(ft < 999),
        'see_2_markers_some_heading_%': 100.0 * sees_two / len(poses),
        'mean_turn_deg': float(np.mean(ft[ft < 999])) if np.any(ft < 999) else float('nan'),
        'worst_turn_deg': float(np.max(ft)),
        'rotation_unsafe_poses_%': 100.0 * unsafe / len(poses),
    }
    # Blind search exactly as mission_controller does it: CCW up to +100 deg,
    # back, then CW to -100 deg.  Count poses where the footprint touches a
    # wall *before* any marker is seen (the robot cannot know its pose yet).
    hit = 0
    for _, p in poses:
        if visible(cfg, p):
            continue
        for a, b in ((0, 100), (100, 0), (0, -100)):
            step = 3 if b > a else -3
            done = False
            for d in range(a, b + step, step):
                q = rotate_in_place(cfg, p, math.radians(d))
                if not all(cfg.arena.contains(x, y, 0.02) for x, y in cfg.robot.footprint_world(q)):
                    hit += 1
                    done = True
                    break
                if visible(cfg, q):
                    done = True
                    break
            if done:
                break
    res['blind_search_wall_touch_%'] = 100.0 * hit / len(poses)
    if verbose:
        print('\n[1] Start zone (%d legal start poses, N/E/S/W)' % len(poses))
        for k, v in res.items():
            print('    %-32s %s' % (k, ('%.1f' % v) if isinstance(v, float) else v))
    return res


def analyse_reloc(cfg, verbose=True):
    m = cfg.mission
    tx, ty = m['reloc_look_target']
    rows = []
    for x in m['dump_x_candidates']:
        y = m['pre_dump_y']
        yaw = math.atan2(ty - y, tx - x)
        v = visible(cfg, (x, y, yaw))
        rows.append((x, y, math.degrees(yaw), v))
    if verbose:
        print('\n[2] Re-localisation from the pre-dump poses (camera aimed at %s)' %
              (m['reloc_look_target'],))
        for x, y, yaw, v in rows:
            desc = ', '.join('id%d %.0fpx @%.1fm' % (i, px, d) for i, px, d, _ in v) or 'NONE'
            print('    pose (%.2f, %.2f) yaw %.0f deg -> %d markers: %s' % (x, y, yaw, len(v), desc))
    return rows


def heatmap(cfg, res=0.1, yaw_step_deg=10):
    a = cfg.arena
    xs = np.arange(a.x_min + 0.3, a.x_max - 0.3 + 1e-9, res)
    ys = np.arange(a.y_min + 0.3, a.y_max - 0.3 + 1e-9, res)
    H = np.zeros((len(ys), len(xs)), dtype=np.int32)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            best = 0
            for deg in range(0, 360, yaw_step_deg):
                best = max(best, len(visible(cfg, (x, y, math.radians(deg)))))
            H[j, i] = best
    return xs, ys, H


def layout(cfg, name):
    """Alternative layouts for comparison (all inside the allowed wall segments)."""
    z = 0.455
    if name == 'all_north':
        pts = [(x, 2.5, -90) for x in (-4.25, -3.85, -3.45, -3.05, -2.65)]
    elif name == 'all_west':
        pts = [(-4.5, y, 0) for y in (2.25, 1.85, 1.45, 1.05, 0.65)]
    elif name == 'corner_cluster':
        pts = [(-4.25, 2.5, -90), (-3.85, 2.5, -90), (-4.5, 2.25, 0), (-4.5, 1.85, 0), (-4.5, 1.45, 0)]
    else:
        return cfg
    cfg2 = ArenaConfig.from_dict(cfg.raw)
    cfg2.markers = [Marker(i, np.array([x, y, z]), math.radians(nyaw)) for i, (x, y, nyaw) in enumerate(pts)]
    return cfg2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(os.path.dirname(HERE), 'config', 'arena.yaml'))
    ap.add_argument('--compare', action='store_true', help='compare against alternative layouts')
    ap.add_argument('--heatmap', default='', help='write a PNG heat map to this path')
    args = ap.parse_args()
    cfg = ArenaConfig.load(args.config)
    print('Marker layout from', args.config)
    for mk in cfg.markers:
        print('  id %d  %-5s  centre (%.2f, %.2f, %.3f)' % (mk.id, mk.wall, *mk.center))
    print('  swing radius when turning in place: %.2f m' % cfg.robot.swing_radius)
    analyse_start(cfg)
    analyse_reloc(cfg)
    if args.compare:
        print('\n[compare] start-zone + re-localisation for other legal layouts')
        for name in ('all_north', 'all_west', 'corner_cluster'):
            c2 = layout(cfg, name)
            r = analyse_start(c2, verbose=False)
            rows = analyse_reloc(c2, verbose=False)
            print('  %-15s no-turn %.0f%%  <=90deg %.0f%%  2-markers %.0f%%  mean turn %.0f deg | '
                  'reloc markers per pre-dump pose: %s' %
                  (name, r['see_marker_without_turning_%'], r['see_marker_within_90deg_%'],
                   r['see_2_markers_some_heading_%'], r['mean_turn_deg'],
                   [len(v) for *_, v in rows]))
    if args.heatmap:
        import cv2
        from rover_cat_autonomy.core.rendering import MapRenderer
        xs, ys, H = heatmap(cfg)
        r = MapRenderer(cfg)
        img = r.base_image()
        r.draw_heatmap(img, xs, ys, H)
        r.draw_markers(img, label=True)
        r.draw_legend_heat(img)
        cv2.imwrite(args.heatmap, img)
        print('\nheat map written to', args.heatmap)


if __name__ == '__main__':
    main()
