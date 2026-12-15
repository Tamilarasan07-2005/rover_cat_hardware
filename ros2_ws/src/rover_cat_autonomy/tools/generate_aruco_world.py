#!/usr/bin/env python3
"""Add the ArUco markers from config/arena.yaml to the arena world.

The markers are built from plain boxes (white plate + black cells), not from a
texture image.  That avoids every Gazebo texture problem (resource paths,
UV flips, mirrored images): what you see is exactly the ArUco bit pattern in
the right orientation, and the world file is fully self-contained.

It also checks the layout against the competition rules before writing.

usage:
  python3 tools/generate_aruco_world.py                       # defaults below
  python3 tools/generate_aruco_world.py --base worlds/caterpillar_arena.sdf \
      --config config/arena.yaml --out worlds/caterpillar_arena_aruco.sdf
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

# Rule limits (PS "Beacon and Marker Placement" + change log, Oct 2026)
MAX_MARKERS = 5          # "If the team chooses to use ONLY markers, a maximum of 5"
MAX_SIZE = 0.25          # "maximum allowable dimensions ... 25 cm x 25 cm"
MAX_TOP = 0.60           # "All markers must be placed within 60 cm of height"


def aruco_bits(dict_name, marker_id):
    """6x6 (for 4x4 dicts) array, 1 = black, including the black border."""
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
    n_bits = int(dict_name.split('_')[1].split('X')[0]) + 2
    if hasattr(aruco, 'generateImageMarker'):
        img = aruco.generateImageMarker(d, marker_id, n_bits, borderBits=1)
    else:  # OpenCV <= 4.6 (Ubuntu 22.04 / ROS 2 Humble)
        img = aruco.drawMarker(d, marker_id, n_bits, borderBits=1)
    return (img < 128).astype(np.uint8)


def black_rects(bits):
    """Merge black cells row by row into horizontal runs -> (row, col0, col1)."""
    rects = []
    for r in range(bits.shape[0]):
        c = 0
        while c < bits.shape[1]:
            if bits[r, c]:
                c0 = c
                while c < bits.shape[1] and bits[r, c]:
                    c += 1
                rects.append((r, c0, c - 1))
            else:
                c += 1
    return rects


def check_rules(cfg):
    zones = cfg['zones']
    s = zones['start']
    m = cfg['markers']
    errors = []
    lst = m['list']
    if len(lst) > MAX_MARKERS:
        errors.append('%d markers > %d allowed' % (len(lst), MAX_MARKERS))
    if m['plate_size'] > MAX_SIZE + 1e-9:
        errors.append('plate %.3f m > %.2f m' % (m['plate_size'], MAX_SIZE))
    if m['size'] >= m['plate_size']:
        errors.append('black square must be smaller than the plate (needs a quiet zone)')
    ids = [e['id'] for e in lst]
    if len(set(ids)) != len(ids):
        errors.append('duplicate marker ids')
    half = 0.5 * m['plate_size']
    for e in lst:
        top = e['z'] + half
        if top > MAX_TOP + 1e-9:
            errors.append('id %d top edge %.3f m > %.2f m' % (e['id'], top, MAX_TOP))
        if e['z'] - half < 0.0:
            errors.append('id %d is below the sand' % e['id'])
        if e['wall'] == 'north':
            ok = abs(e['y'] - s['y_max']) < 1e-6 and s['x_min'] <= e['x'] - half and e['x'] + half <= s['x_max']
            ok = ok and abs(e['normal_yaw_deg'] + 90.0) < 1e-6
        elif e['wall'] == 'west':
            ok = abs(e['x'] - s['x_min']) < 1e-6 and s['y_min'] <= e['y'] - half and e['y'] + half <= s['y_max']
            ok = ok and abs(e['normal_yaw_deg']) < 1e-6
        else:
            ok = False
        if not ok:
            errors.append('id %d is not fully on a start-zone wall segment (north y=%.2f x[%.2f,%.2f] '
                          'or west x=%.2f y[%.2f,%.2f])' % (e['id'], s['y_max'], s['x_min'], s['x_max'],
                                                          s['x_min'], s['y_min'], s['y_max']))
    return errors


def marker_model_sdf(e, m):
    bits = aruco_bits(m['dictionary'], int(e['id']))
    n = bits.shape[0]
    size = float(m['size'])
    plate = float(m['plate_size'])
    off = float(m.get('surface_offset', 0.003))
    cell = size / n
    cell_t = 0.001
    plate_t = max(off - 1.5 * cell_t, 0.0005)
    yaw = math.radians(float(e['normal_yaw_deg']))
    # model frame: +X out of the wall (towards the robot), +Y = marker right, +Z = up
    out = []
    out.append('    <!-- ArUco %s id %d on the %s wall of the start zone: %.0f x %.0f cm sheet, '
               '%.0f cm black square, top edge %.0f cm -->' %
               (m['dictionary'], e['id'], e['wall'], plate * 100, plate * 100, size * 100,
                (e['z'] + plate / 2) * 100))
    out.append('    <model name="aruco_marker_%d">' % e['id'])
    out.append('      <static>true</static>')
    out.append('      <pose>%.4f %.4f %.4f 0 0 %.6f</pose>' % (e['x'], e['y'], e['z'], yaw))
    out.append('      <link name="link">')
    out.append('        <visual name="plate">')
    out.append('          <pose>%.5f 0 0 0 0 0</pose>' % (plate_t / 2))
    out.append('          <geometry><box><size>%.5f %.4f %.4f</size></box></geometry>' % (plate_t, plate, plate))
    out.append('          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
               '<specular>0 0 0 1</specular></material>')
    out.append('        </visual>')
    for k, (r, c0, c1) in enumerate(black_rects(bits)):
        w = (c1 - c0 + 1) * cell
        yc = (0.5 * (c0 + c1) + 0.5) * cell - size / 2
        zc = size / 2 - (r + 0.5) * cell
        out.append('        <visual name="cell_%d"><pose>%.5f %.5f %.5f 0 0 0</pose>'
                   '<geometry><box><size>%.4f %.5f %.5f</size></box></geometry>'
                   '<material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse>'
                   '<specular>0 0 0 1</specular></material></visual>' %
                   (k, off - cell_t / 2, yc, zc, cell_t, w, cell))
    out.append('      </link>')
    out.append('    </model>')
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default=os.path.join(PKG, 'worlds', 'caterpillar_arena.sdf'))
    ap.add_argument('--config', default=os.path.join(PKG, 'config', 'arena.yaml'))
    ap.add_argument('--out', default=os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    errs = check_rules(cfg)
    if errs:
        print('Marker layout breaks the rules:')
        for e in errs:
            print('  -', e)
        sys.exit(1)

    with open(args.base) as f:
        world = f.read()
    if 'aruco_marker_' in world:
        print('base world already contains markers - use the original caterpillar_arena.sdf')
        sys.exit(1)
    m = cfg['markers']
    block = ['', '    <!-- ============ ARUCO MARKERS (start-zone walls only, generated by '
                 'tools/generate_aruco_world.py) ============',
             '         Rules: only on the wall attached to the start zone, max 5, <= 25 x 25 cm, '
             'top edge <= 60 cm, one tag per sheet. -->']
    for e in m['list']:
        block.append(marker_model_sdf(e, m))
    block.append('')
    idx = world.rfind('</world>')
    world = world[:idx] + '\n'.join(block) + '\n  ' + world[idx:]
    with open(args.out, 'w') as f:
        f.write(world)
    print('wrote %s with %d markers (%s, %.0f cm black square on %.0f cm sheet)' %
          (args.out, len(m['list']), m['dictionary'], m['size'] * 100, m['plate_size'] * 100))
    for e in m['list']:
        print('  id %d  %-5s wall  centre (%.2f, %.2f)  height %.2f-%.2f m' %
              (e['id'], e['wall'], e['x'], e['y'], e['z'] - m['plate_size'] / 2, e['z'] + m['plate_size'] / 2))


if __name__ == '__main__':
    main()
