#!/usr/bin/env python3
"""Make a test world with a random boulder / crater layout (for validation runs only).

  python3 random_world.py --seed 4 --out /tmp/world_4.sdf      # writes world_4.sdf + world_4.truth.json
  python3 random_world.py --original --out /tmp/world_0.sdf    # the original layout, plus its truth file

Starts from worlds/caterpillar_arena_aruco.sdf (walls, zones, the 5 markers) and replaces
the boulders and the crater-cut sand layer.  The *.truth.json file is read only by
gz_evaluator.py to score collisions - the autonomy never sees it.
"""
import argparse
import json
import math
import os
import random
import re

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.dirname(HERE))
ARENA = dict(x_min=-4.5, x_max=4.5, y_min=-2.5, y_max=2.5)

ORIGINAL = dict(
    boulders=[(-1.65, 1.73, 0.15, 0.20), (0.85, 2.0, 0.18, 0.35), (-4.1, -0.2, 0.17, 0.30),
              (-0.9, -1.45, 0.17, 0.25), (-1.2, -1.9, 0.20, 0.40), (0.7, -0.95, 0.19, 0.30),
              (2.5, 1.5, 0.15, 0.20), (4.1, 1.9, 0.17, 0.30), (2.5, -2.0, 0.15, 0.25)],
    craters=[(-0.10, 1.90, 0.50), (-0.50, -0.60, 0.45), (-1.60, 0.90, 0.40), (3.90, 0.00, 0.50)])

# keep-out areas: rule-free zones and the mission's fixed spots (start, construction/berm, survey,
# pre-dump row, dig line) - real arenas keep these clear too
KEEP_OUT = [(-4.5, -2.05, 0.1, 2.5),         # start zone + 0.45 m (room to drive out of it)
            (-4.5, -2.5, -2.5, -0.95),      # construction zone / berm
            (-4.0, -2.2, -0.95, 0.35),      # pre-dump row in front of the berm
            (0.85, 2.0, -2.5, 2.5)]         # dig line x = 1.4 (rear at 1.1, bucket reaches x ~ 2.0)


def _free(x, y, r):
    for x0, x1, y0, y1 in KEEP_OUT:
        if x0 - r < x < x1 + r and y0 - r < y < y1 + r:
            return False
    a = ARENA
    return a['x_min'] + 0.35 + r < x < a['x_max'] - 0.35 - r and a['y_min'] + 0.35 + r < y < a['y_max'] - 0.35 - r


def random_layout(seed, n_obst_boulders=6, n_obst_craters=3, n_exc_boulders=3, n_exc_craters=1, gap=1.0):
    """gap: free space between obstacle edges - the robot is 0.63 m wide and keeps ~0.15 m off each
    side, so narrower gaps make the field impassable (the competition field is passable by design)."""
    rng = random.Random(seed)
    placed = []          # (x, y, radius_for_spacing)
    boulders, craters = [], []

    def ok(x, y, r):
        return _free(x, y, r) and all(math.hypot(x - px, y - py) > r + pr + gap for px, py, pr in placed)

    def sample(xr, kind, n):
        for _ in range(n):
            for _ in range(4000):
                x, y = rng.uniform(*xr), rng.uniform(-2.2, 2.2)
                if kind == 'b':
                    r = rng.choice([0.15, 0.16, 0.17, 0.18, 0.19, 0.20])
                    if ok(x, y, r):
                        boulders.append((round(x, 2), round(y, 2), r, rng.choice([0.20, 0.25, 0.30, 0.35, 0.40])))
                        placed.append((x, y, r))
                        break
                else:
                    s = rng.choice([0.40, 0.45, 0.50])
                    if ok(x, y, s * 0.71):
                        craters.append((round(x, 2), round(y, 2), s))
                        placed.append((x, y, s * 0.71))
                        break
    sample((-2.4, 0.9), 'c', n_obst_craters)
    sample((-4.3, 0.9), 'b', n_obst_boulders)
    sample((2.1, 4.2), 'c', n_exc_craters)
    sample((2.1, 4.3), 'b', n_exc_boulders)
    return dict(boulders=boulders, craters=craters)


SAND = '<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>'
MAT = '<material><ambient>0.76 0.65 0.46 1</ambient><diffuse>0.76 0.65 0.46 1</diffuse></material>'


def sand_top(craters):
    """Top sand layer (z -0.2..0) as boxes with square holes for the craters."""
    xs = sorted({ARENA['x_min'], ARENA['x_max']} | {c[0] - c[2] / 2 for c in craters} | {c[0] + c[2] / 2 for c in craters})
    ys = sorted({ARENA['y_min'], ARENA['y_max']} | {c[1] - c[2] / 2 for c in craters} | {c[1] + c[2] / 2 for c in craters})
    xs = [x for x in xs if ARENA['x_min'] <= x <= ARENA['x_max']]
    ys = [y for y in ys if ARENA['y_min'] <= y <= ARENA['y_max']]

    def in_pit(x, y):
        return any(abs(x - c[0]) < c[2] / 2 - 1e-6 and abs(y - c[1]) < c[2] / 2 - 1e-6 for c in craters)
    parts = []
    for j in range(len(ys) - 1):
        y0, y1 = ys[j], ys[j + 1]
        run = None
        for i in range(len(xs) - 1):
            x0, x1 = xs[i], xs[i + 1]
            solid = not in_pit(0.5 * (x0 + x1), 0.5 * (y0 + y1))
            if solid and run is None:
                run = x0
            if (not solid or i == len(xs) - 2) and run is not None:
                end = x1 if solid else x0
                parts.append((run, end, y0, y1))
                run = None
    out = ['    <model name="sand_top">\n      <static>true</static>\n      <link name="link">']
    for k, (x0, x1, y0, y1) in enumerate(parts):
        if x1 - x0 < 1e-4 or y1 - y0 < 1e-4:
            continue
        pose = '%.4f %.4f -0.1 0 0 0' % (0.5 * (x0 + x1), 0.5 * (y0 + y1))
        size = '%.4f %.4f 0.2' % (x1 - x0, y1 - y0)
        out.append('        <collision name="s%d"><pose>%s</pose><geometry><box><size>%s</size></box></geometry>%s</collision>'
                   % (k, pose, size, SAND))
        out.append('        <visual name="v%d"><pose>%s</pose><geometry><box><size>%s</size></box></geometry>%s</visual>'
                   % (k, pose, size, MAT))
    out.append('      </link>\n    </model>')
    return '\n'.join(out)


def boulder_models(boulders):
    out = []
    for k, (x, y, r, h) in enumerate(boulders):
        out.append('''    <model name="boulder_%d"><static>true</static><pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder></geometry><material><ambient>0.4 0.4 0.4 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
      </link></model>''' % (k, x, y, h / 2, r, h, r, h))
    return '\n'.join(out)


def make_world(layout, base_sdf):
    s = open(base_sdf).read()
    s = re.sub(r'\s*<model name="sand_top">.*?</model>', '', s, flags=re.S)
    s = re.sub(r'\s*<model name="boulder_[^"]*">.*?</model>', '', s, flags=re.S)
    insert = '\n' + sand_top(layout['craters']) + '\n' + boulder_models(layout['boulders']) + '\n'
    return s.replace('  </world>', insert + '  </world>')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--original', action='store_true')
    ap.add_argument('--out', required=True)
    ap.add_argument('--base', default=os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    a = ap.parse_args()
    layout = ORIGINAL if a.original else random_layout(a.seed)
    if a.original:
        s = open(a.base).read()
    else:
        s = make_world(layout, a.base)
    open(a.out, 'w').write(s)
    truth = dict(arena=ARENA, boulders=layout['boulders'], craters=layout['craters'],
                 layout='original' if a.original else 'random seed %d' % a.seed)
    tp = os.path.splitext(a.out)[0] + '.truth.json'
    json.dump(truth, open(tp, 'w'), indent=1)
    print('wrote %s (%d boulders, %d craters) and %s' % (a.out, len(layout['boulders']), len(layout['craters']), tp))


if __name__ == '__main__':
    main()
