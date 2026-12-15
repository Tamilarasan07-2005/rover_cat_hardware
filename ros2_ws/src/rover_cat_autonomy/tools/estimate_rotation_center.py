#!/usr/bin/env python3
"""Measure robot.rotation_center_x (the skid-steer pivot point) from ArUco fixes - no ground truth.

Put the robot in the start zone looking at the markers, start the autonomy stack with
`autostart:=false` (so the mission does not drive), then run

  ros2 run ... / python3 estimate_rotation_center.py --drive      # turns +-25 deg on the spot by itself
  python3 estimate_rotation_center.py                             # or turn it yourself with teleop

It listens to /aruco/fix (raw marker fixes of base_link in the map frame).  When the robot turns on
the spot about a point xc ahead of base_link, that point stays put:
    p1 + xc * (cos th1, sin th1) = p2 + xc * (cos th2, sin th2)
(and the same with a small sideways offset yc), so every pair of fixes ~10+ deg apart gives a
least-squares estimate.  Put the result in config/arena.yaml -> robot.rotation_center_x / _y.
(Gazebo gives x ~0.415 m - the front axle - and y ~ -0.035 m.)
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Est(Node):
    def __init__(self):
        super().__init__('estimate_rotation_center')
        self.fixes = []
        self.create_subscription(PoseWithCovarianceStamped, '/aruco/fix', self.on_fix, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_fix(self, m):
        p = m.pose.pose
        self.fixes.append((p.position.x, p.position.y, yaw_of(p.orientation)))


def solve(fixes, min_dth=math.radians(10)):
    """Least squares for the pivot c = (cx, cy) in base_link: p1 + R(th1) c = p2 + R(th2) c."""
    A, b = [], []
    for i in range(len(fixes)):
        for j in range(i + 1, len(fixes)):
            x1, y1, t1 = fixes[i]
            x2, y2, t2 = fixes[j]
            if abs(math.atan2(math.sin(t2 - t1), math.cos(t2 - t1))) < min_dth:
                continue
            c1, s1, c2, s2 = math.cos(t1), math.sin(t1), math.cos(t2), math.sin(t2)
            A += [[c1 - c2, -(s1 - s2)], [s1 - s2, c1 - c2]]
            b += [x2 - x1, y2 - y1]
    if len(A) < 4:
        return None, 0
    c, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
    return (float(c[0]), float(c[1])), len(A) // 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drive', action='store_true', help='turn +-25 deg on the spot automatically')
    ap.add_argument('--duration', type=float, default=40.0)
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Est()
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < a.duration:
        if a.drive:
            tw = Twist()
            tw.angular.z = 0.3 if int((time.time() - t0) / 3.0) % 2 == 0 else -0.3   # +-~25 deg sweeps
            if (time.time() - t0) % 3.0 > 1.5:
                tw.angular.z = 0.0                                                   # stand still for clean fixes
            n.pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.05)
    n.pub.publish(Twist())
    c, pairs = solve(n.fixes)
    if c is None:
        print('not enough fixes from different headings (%d fixes) - keep a marker in view while turning' % len(n.fixes))
    else:
        print('rotation_center_x = %.3f m, rotation_center_y = %.3f m  (%d fixes, %d pairs)'
              '  -> config/arena.yaml robot.rotation_center_x / _y' % (c[0], c[1], len(n.fixes), pairs))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
