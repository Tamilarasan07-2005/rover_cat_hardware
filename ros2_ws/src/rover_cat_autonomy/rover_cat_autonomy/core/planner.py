"""Grid A* on the inflated cost map + path shortcutting."""
import heapq
import math
from collections import deque

import numpy as np

from .costmap import CostMap

SQ2 = math.sqrt(2.0)
NBRS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


def nearest_free(cm: CostMap, i, j, max_r_cells=20):
    """BFS from (i, j) to the closest non-lethal cell."""
    spec = cm.spec
    if spec.in_bounds(i, j) and not cm.lethal[j, i]:
        return i, j
    seen = {(i, j)}
    q = deque([(i, j, 0)])
    while q:
        ci, cj, d = q.popleft()
        if d > max_r_cells:
            break
        for di, dj, _ in NBRS:
            ni, nj = ci + di, cj + dj
            if (ni, nj) in seen or not spec.in_bounds(ni, nj):
                continue
            seen.add((ni, nj))
            if not cm.lethal[nj, ni]:
                return ni, nj
            q.append((ni, nj, d + 1))
    return None


def astar(cm: CostMap, start_xy, goal_xy, goal_tolerance_cells=2):
    """Returns (path [(x,y),...], info) or (None, reason)."""
    spec = cm.spec
    si, sj = spec.world_to_cell(*start_xy)
    gi, gj = spec.world_to_cell(*goal_xy)
    if not spec.in_bounds(si, sj) or not spec.in_bounds(gi, gj):
        return None, 'out of map'
    s = nearest_free(cm, si, sj, 14)          # escape if we start inside an inflated area
    if s is None:
        return None, 'start blocked'
    g = nearest_free(cm, gi, gj, goal_tolerance_cells)
    if g is None:
        return None, 'goal blocked'
    W, H = spec.width, spec.height
    lethal = cm.lethal.ravel().tolist()
    cost = cm.cost.ravel().tolist()
    start = s[1] * W + s[0]
    goal = g[1] * W + g[0]
    gx, gy = g
    gscore = {start: 0.0}
    parent = {start: -1}
    closed = bytearray(W * H)
    openq = [(math.hypot(s[0] - gx, s[1] - gy), 0.0, start)]
    found = False
    while openq:
        f, gc, cur = heapq.heappop(openq)
        if closed[cur]:
            continue
        if cur == goal:
            found = True
            break
        closed[cur] = 1
        ci, cj = cur % W, cur // W
        for di, dj, step in NBRS:
            ni, nj = ci + di, cj + dj
            if ni < 0 or nj < 0 or ni >= W or nj >= H:
                continue
            n = nj * W + ni
            if closed[n] or lethal[n]:
                continue
            if di and dj and (lethal[cj * W + ni] or lethal[nj * W + ci]):
                continue   # no corner cutting
            ng = gc + step * (1.0 + cost[n])
            if ng < gscore.get(n, 1e18):
                gscore[n] = ng
                parent[n] = cur
                heapq.heappush(openq, (ng + math.hypot(ni - gx, nj - gy), ng, n))
    if not found:
        return None, 'no path'
    cells = []
    c = goal
    while c != -1:
        cells.append((c % W, c // W))
        c = parent[c]
    cells.reverse()
    pts = [spec.cell_to_world(i, j) for i, j in cells]
    pts[-1] = tuple(goal_xy) if g == (gi, gj) else pts[-1]
    pts = [tuple(start_xy)] + pts[1:] if s == (si, sj) else [tuple(start_xy)] + pts
    return shortcut(cm, pts), 'ok'


def _segment_cells(cm, a, b):
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(d / (cm.spec.res * 0.5)) + 1)
    xs = np.linspace(a[0], b[0], n)
    ys = np.linspace(a[1], b[1], n)
    ii, jj = cm.spec.cells_of(np.stack([xs, ys], 1))
    return ii, jj


def shortcut(cm: CostMap, pts):
    """Greedy line-of-sight smoothing that never gets closer to obstacles than
    the original A* path did over the skipped stretch."""
    if len(pts) <= 2:
        return pts
    pc = []
    for p in pts:
        i, j = cm.spec.world_to_cell(*p)
        pc.append(cm.cost[j, i] if cm.spec.in_bounds(i, j) else 1e3)
    out = [pts[0]]
    k = 0
    while k < len(pts) - 1:
        best = k + 1
        # extend the straight segment until it would cut a corner
        for m in range(k + 2, len(pts)):
            ii, jj = _segment_cells(cm, pts[k], pts[m])
            if len(ii) == 0 or np.any(cm.lethal[jj, ii]):
                break
            if np.max(cm.cost[jj, ii]) > max(pc[k:m + 1]) + 0.05:
                break
            best = m
        out.append(pts[best])
        k = best
    return densify(out, 0.10)


def densify(pts, step):
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


def path_blocked(cm: CostMap, path, from_idx=0, horizon_m=2.5):
    """True if any of the next `horizon_m` of the path is now lethal."""
    if not path:
        return False
    acc = 0.0
    for k in range(max(from_idx, 1), len(path)):
        a, b = path[k - 1], path[k]
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if cm.is_lethal(*b):
            return True
        if acc > horizon_m:
            break
    return False


def path_length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))


def footprint_circles(robot):
    """Cover the rectangular footprint with 3 circles along the body: [(x_offset, radius)]."""
    L = robot.front + robot.back
    seg = L / 3.0
    r = math.hypot(seg / 2.0, robot.half_width)
    return [(-robot.back + seg * (k + 0.5), r) for k in range(3)]


def footprint_violation(cm: CostMap, path, robot, clear=0.07, skip_start_m=0.3, skip_end_m=0.5):
    """First (x, y) where the robot, heading along the path, would touch a sensed obstacle.
    The first / last stretch is skipped: we are already at the start, and goals are only
    accepted when the robot can turn on the spot there (Mission._goal_clear)."""
    circles = footprint_circles(robot)
    n = len(path)
    total = path_length(path)
    travelled = 0.0
    for i in range(n - 1):
        if i > 0:
            travelled += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        if travelled < skip_start_m or travelled > total - skip_end_m:
            continue
        j = min(i + 3, n - 1)
        th = math.atan2(path[j][1] - path[i][1], path[j][0] - path[i][0])
        c, s = math.cos(th), math.sin(th)
        for off, rad in circles:
            px, py = path[i][0] + c * off, path[i][1] + s * off
            do, _ = cm.clearance(px, py)
            if do < rad + clear:
                return (px, py)
    return None


def plan_with_footprint(cm: CostMap, occupied, outside, start_xy, goal_xy, robot, iters=6):
    """A* on the circular approximation, then push the route away from spots where
    the long body (bucket end) would clip an obstacle.  Returns (path, why, tight)."""
    path, why = astar(cm, start_xy, goal_xy)
    if path is None:
        return None, why, False
    occ = occupied.copy()
    sx, sy = cm.spec.world_to_cell(*start_xy)
    gx, gy = cm.spec.world_to_cell(*goal_xy)
    keep_out = int(round(0.6 / cm.spec.res))
    for _ in range(iters):
        v = footprint_violation(cm, path, robot)
        if v is None:
            return path, 'ok', False
        i, j = cm.spec.world_to_cell(*v)
        if max(abs(i - gx), abs(j - gy)) < keep_out or max(abs(i - sx), abs(j - sy)) < keep_out:
            break             # never block the goal / start themselves
        rr = 2
        occ[max(0, j - rr):j + rr + 1, max(0, i - rr):i + rr + 1] = True     # virtual obstacle
        work = CostMap(cm.spec, cm.obstacle_lethal, cm.wall_lethal, cm.inflate, cm.gain).build(occ, outside)
        p2, _ = astar(work, start_xy, goal_xy)
        if p2 is None or math.hypot(p2[-1][0] - goal_xy[0], p2[-1][1] - goal_xy[1]) > 0.12:
            break
        path = p2
    return path, 'ok', footprint_violation(cm, path, robot) is not None
