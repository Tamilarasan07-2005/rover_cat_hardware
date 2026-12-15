#!/usr/bin/env python3
"""Drives the supervisor with fake joystick presses and checks the whole chain
(/joy -> supervisor -> /cmd_vel -> drive node -> fake motors -> /wheel_odom -> /odom, and
 bucket -> bucket_driver -> fake ESP32).  Prints PASS/FAIL per check."""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

A, B, X, Y, LB, RB, BACK, START = 0, 1, 2, 3, 4, 5, 6, 7


class Bench(Node):
    def __init__(self):
        super().__init__('bench')
        self.pub = self.create_publisher(Joy, '/joy', 10)
        self.mode, self.odom, self.bucket, self.cmd = {}, None, {}, Twist()
        self.modes_seen = []
        self.max_v = 0.0
        self.max_w = 0.0
        self.create_subscription(String, '/rover/mode', self.on_mode, 10)
        self.create_subscription(String, '/bucket/state', lambda m: setattr(self, 'bucket', json.loads(m.data)), 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.axes = [0.0] * 8
        self.buttons = [0] * 11
        self.create_timer(0.05, self.send)

    def on_mode(self, m):
        self.mode = json.loads(m.data)
        lbl = self.mode.get('label')
        if not self.modes_seen or self.modes_seen[-1] != lbl:
            self.modes_seen.append(lbl)

    def on_cmd(self, m):
        self.cmd = m
        self.max_v = max(self.max_v, abs(m.linear.x))
        self.max_w = max(self.max_w, abs(m.angular.z))

    def send(self):
        j = Joy()
        j.header.stamp = self.get_clock().now().to_msg()
        j.axes, j.buttons = list(self.axes), list(self.buttons)
        self.pub.publish(j)

    def wait(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def press(self, b, hold=0.2):
        self.buttons[b] = 1
        self.wait(hold)
        self.buttons[b] = 0
        self.wait(0.2)

    def pos(self):
        p = self.odom.pose.pose.position
        return p.x, p.y


def check(name, ok, info=''):
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, info), flush=True)
    return ok


def main():
    rclpy.init()
    n = Bench()
    res = []
    n.wait(8.0)          # imu calibration + odom
    res.append(check('supervisor up in MANUAL', n.mode.get('mode') == 'MANUAL', n.mode.get('label')))
    res.append(check('fused /odom published', n.odom is not None))
    res.append(check('ESP32 connected', bool(n.bucket.get('connected')), str(n.bucket)))

    # manual drive: RB + left stick forward
    n.buttons[RB] = 1
    n.axes[1] = 1.0
    n.max_v = 0
    x0 = n.pos()
    n.wait(3.0)
    n.axes[1] = 0.0
    n.buttons[RB] = 0
    n.wait(2.0)
    d = math.dist(x0, n.pos())
    res.append(check('manual drive moves the rover', d > 0.15, 'moved %.2f m, max v %.2f' % (d, n.max_v)))
    res.append(check('manual speed limited by scale 50%', n.max_v <= 0.2 + 1e-6, '%.2f' % n.max_v))

    # no deadman -> no motion
    n.axes[1] = 1.0
    n.max_v = 0
    n.wait(1.0)
    n.axes[1] = 0.0
    res.append(check('deadman released -> zero cmd', n.max_v == 0.0))

    # AUTO-EXCAVATE
    x0 = n.pos()
    n.press(Y)
    res.append(check('Y starts AUTO_DIG', n.mode.get('mode') == 'AUTO_DIG', n.mode.get('label')))
    t0 = time.monotonic()
    far = 0.0
    while n.mode.get('mode') == 'AUTO_DIG' and time.monotonic() - t0 < 60:
        n.wait(0.2)
        far = max(far, math.dist(x0, n.pos()))
    dt = time.monotonic() - t0
    end = math.dist(x0, n.pos())
    res.append(check('AUTO_DIG completes and returns to MANUAL', n.mode.get('mode') == 'MANUAL', '%.1f s' % dt))
    res.append(check('dig pushes ~0.30 m in and backs out', 0.25 < far < 0.40 and end < 0.08,
                     'max %.2f m, end %.2f m' % (far, end)))
    res.append(check('bucket ends lifted (out of the sand)', abs(n.mode.get('lift', 0) - 0.30) < 1e-6,
                     'lift %.2f' % n.mode.get('lift', 0)))

    # AUTO-DUMP, then abort halfway with BACK
    n.press(X)
    res.append(check('X starts AUTO_DUMP', n.mode.get('mode') == 'AUTO_DUMP', n.mode.get('label')))
    n.wait(2.0)
    n.press(BACK)
    res.append(check('BACK aborts to MANUAL', n.mode.get('mode') == 'MANUAL'))

    # automation refused while driving
    n.buttons[RB] = 1
    n.axes[1] = 0.5
    n.wait(0.3)
    n.press(Y)
    res.append(check('Y ignored while driving', n.mode.get('mode') == 'MANUAL', n.mode.get('message')))
    n.buttons[RB] = 0
    n.axes[1] = 0.0
    n.wait(1.0)

    # full AUTO-DUMP
    n.press(X)
    t0 = time.monotonic()
    while n.mode.get('mode') == 'AUTO_DUMP' and time.monotonic() - t0 < 60:
        n.wait(0.2)
    res.append(check('AUTO_DUMP completes', n.mode.get('mode') == 'MANUAL', '%.1f s' % (time.monotonic() - t0)))

    # E-STOP during autonomy
    n.press(A)
    n.max_w = 0
    n.wait(4.0)
    res.append(check('A starts AUTONOMY (mission running)', n.mode.get('mode') == 'AUTONOMY',
                     '%s / mission %s' % (n.mode.get('label'), n.mode.get('mission'))))
    res.append(check('mission commands reach /cmd_vel (marker search turn)', n.max_w > 0.05, 'max w %.2f' % n.max_w))
    n.press(B)
    n.max_v = n.max_w = 0
    n.wait(1.0)
    res.append(check('B = E-STOP: zero cmd, mission stopped',
                     n.mode.get('mode') == 'ESTOP' and n.max_v == 0 and n.max_w == 0,
                     'mission %s' % n.mode.get('mission')))
    n.press(START)
    res.append(check('Start clears E-STOP', n.mode.get('mode') == 'MANUAL'))
    print('modes seen: %s' % n.modes_seen)
    print('RESULT: %d/%d passed' % (sum(res), len(res)))
    sys.exit(0 if all(res) else 1)


if __name__ == '__main__':
    main()
