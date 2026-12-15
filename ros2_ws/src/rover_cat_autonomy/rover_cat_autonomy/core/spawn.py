"""Random legal start pose inside the start zone (used by sim.launch.py).

Rules: "Robots will start from a randomly assigned position and orientation",
the judges align the robot North/South/East/West, and at the start the robot
may not occupy any location outside the starting zone.
"""
import math
import random

from .geometry import se2_compose

CARDINAL = {'E': 0.0, 'N': math.pi / 2, 'W': math.pi, 'S': -math.pi / 2}


def random_start_pose(cfg, seed=None, margin=0.05, any_yaw=False, swing_safe=False, tries=10000):
    """Returns (x, y, yaw, facing) for base_link with the whole footprint inside the start zone.

    swing_safe=True only returns poses where turning on the spot cannot touch a wall
    (useful for unattended sim runs with the autonomous marker search)."""
    rng = random.Random(seed)
    z = cfg.zones['start']
    for _ in range(tries):
        if any_yaw:
            yaw = rng.uniform(-math.pi, math.pi)
            facing = '%.0fdeg' % math.degrees(yaw)
        else:
            facing = rng.choice(list(CARDINAL))
            yaw = CARDINAL[facing]
        x = rng.uniform(z.x_min, z.x_max)
        y = rng.uniform(z.y_min, z.y_max)
        if not all(z.contains(px, py, margin) for px, py in cfg.robot.footprint_world((x, y, yaw))):
            continue
        if swing_safe:
            rc = se2_compose((x, y, yaw), (cfg.robot.rotation_center_x, 0.0, 0.0))
            if not cfg.arena.contains(rc[0], rc[1], cfg.robot.swing_radius + 0.03):
                continue
        return x, y, yaw, facing
    raise RuntimeError('could not find a legal start pose')


def turning_is_safe(cfg, pose, margin=0.03):
    rc = se2_compose(pose, (cfg.robot.rotation_center_x, 0.0, 0.0))
    return cfg.arena.contains(rc[0], rc[1], cfg.robot.swing_radius + margin)
