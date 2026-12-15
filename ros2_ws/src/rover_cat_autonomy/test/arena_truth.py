"""Ground-truth obstacles of caterpillar_arena.sdf - used ONLY by the tests to
score the robot (never given to the autonomy code)."""
BOULDERS = [  # (x, y, radius, height)
    (-1.65, 1.73, 0.15, 0.20), (0.85, 2.0, 0.18, 0.35), (-4.1, -0.2, 0.17, 0.30),
    (-0.9, -1.45, 0.17, 0.25), (-1.2, -1.9, 0.20, 0.40), (0.7, -0.95, 0.19, 0.30),
    (2.5, 1.5, 0.15, 0.20), (4.1, 1.9, 0.17, 0.30), (2.5, -2.0, 0.15, 0.25),
]
CRATERS = [  # (x, y, side) square pits, 0.2 m deep
    (-0.10, 1.90, 0.50), (-0.50, -0.60, 0.45), (-1.60, 0.90, 0.40), (3.90, 0.00, 0.50),
]


def truth_occupancy(spec):
    import numpy as np
    xs, ys = spec.centers()
    occ = np.zeros(xs.shape, bool)
    for x, y, r, _ in BOULDERS:
        occ |= (xs - x) ** 2 + (ys - y) ** 2 <= r * r
    for x, y, s in CRATERS:
        occ |= (abs(xs - x) <= s / 2) & (abs(ys - y) <= s / 2)
    return occ


def footprint_collides(cfg, pose, include_excavation=False):
    """True if the robot footprint touches a boulder/crater in the obstacle zone or a wall."""
    from shapely.geometry import Point, Polygon, box
    fp = Polygon(cfg.robot.footprint_world(pose))
    a = cfg.arena
    if not box(a.x_min, a.y_min, a.x_max, a.y_max).contains(fp):
        return 'wall'
    exc = cfg.zones['excavation']
    for x, y, r, _ in BOULDERS:
        if exc.contains(x, y) and not include_excavation:
            continue
        if fp.intersects(Point(x, y).buffer(r)):
            return 'boulder@(%.2f,%.2f)' % (x, y)
    for x, y, s in CRATERS:
        if exc.contains(x, y) and not include_excavation:
            continue
        if fp.intersects(box(x - s / 2, y - s / 2, x + s / 2, y + s / 2)):
            return 'crater@(%.2f,%.2f)' % (x, y)
    return None
