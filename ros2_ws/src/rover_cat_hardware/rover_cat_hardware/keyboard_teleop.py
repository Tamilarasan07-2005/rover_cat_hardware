#!/usr/bin/env python3
# Copied unchanged from det.txt.
"""
Keyboard teleop for the 4-wheel RobStride robot. Publishes geometry_msgs/Twist on /cmd_vel
at 10 Hz (so the drive node's watchdog stops the robot if this program dies).
Arc turns while driving, plus slow rotation in place.

Keys:
    f   forward                 r   reverse
    a   forward-left arc        d   forward-right arc
    z   reverse-left arc        c   reverse-right arc
    q   rotate anticlockwise    e   rotate clockwise   (in place)
    s   STOP
    +   increase speed          -   decrease speed
        (while rotating, +/- change the rotation speed)
    ]   wider turn              [   tighter turn
    x   quit (stops the robot)
A command stays active until you press another key. Press s to stop.

Run (second terminal, while robot_drive_node.py is running):
    python3 robot_keyboard_teleop.py
    python3 robot_keyboard_teleop.py --ros-args -p linear_speed:=0.2 -p turn_radius:=1.5
"""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# key: (linear direction, angular direction, label)   angular + = anticlockwise
KEYS = {
    "f": (1.0, 0.0, "FORWARD"),
    "r": (-1.0, 0.0, "REVERSE"),
    "a": (1.0, 1.0, "FORWARD LEFT"),
    "d": (1.0, -1.0, "FORWARD RIGHT"),
    "z": (-1.0, -1.0, "REVERSE LEFT"),
    "c": (-1.0, 1.0, "REVERSE RIGHT"),
    "q": (0.0, 1.0, "ROTATE LEFT"),
    "e": (0.0, -1.0, "ROTATE RIGHT"),
    "s": (0.0, 0.0, "STOP"),
}


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Teleop(Node):
    def __init__(self):
        super().__init__("robot_keyboard_teleop")
        self.declare_parameter("linear_speed", 0.2)      # m/s at start
        self.declare_parameter("speed_step", 0.05)       # m/s per +/-
        self.declare_parameter("min_speed", 0.05)
        self.declare_parameter("max_speed", 0.4)         # match drive node max_linear
        self.declare_parameter("turn_radius", 1.5)       # m at start
        self.declare_parameter("radius_step", 0.1)
        self.declare_parameter("min_turn_radius", 0.8)   # match drive node
        self.declare_parameter("max_turn_radius", 3.0)

        self.declare_parameter("max_angular", 0.4)       # match drive node

        def p(name):
            return float(self.get_parameter(name).value)

        self.step = p("speed_step")
        self.min_speed, self.max_speed = p("min_speed"), p("max_speed")
        self.r_step = p("radius_step")
        self.min_r, self.max_r = p("min_turn_radius"), p("max_turn_radius")
        self.speed = clamp(p("linear_speed"), self.min_speed, self.max_speed)
        self.radius = clamp(p("turn_radius"), self.min_r, self.max_r)

        self.max_ang = p("max_angular")
        self.declare_parameter("spin_speed", 0.25)       # rad/s at start
        self.spin = clamp(p("spin_speed"), 0.1, self.max_ang)

        self.lin_dir = 0.0
        self.ang_dir = 0.0
        self.label = "STOP"

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(0.1, self.publish)

    def command(self):
        """(linear m/s, angular rad/s). Yaw rate follows speed, capped at max_angular."""
        if self.spinning():
            return 0.0, self.ang_dir * self.spin
        yaw = min(self.speed / self.radius, self.max_ang)
        return self.lin_dir * self.speed, self.ang_dir * yaw

    def spinning(self):
        return self.lin_dir == 0.0 and self.ang_dir != 0.0

    def publish(self):
        t = Twist()
        t.linear.x, t.angular.z = self.command()
        self.pub.publish(t)

    def status(self):
        lin, ang = self.command()
        text = (f"{self.label:<14} lin {lin:+.2f} m/s  ang {ang:+.2f} rad/s  "
                f"(speed {self.speed:.2f}, radius {self.radius:.1f} m, spin {self.spin:.2f})")
        print(f"\r{text:<105}", end="", flush=True)

    def handle_key(self, key):
        """Return False to quit."""
        if key in KEYS:
            self.lin_dir, self.ang_dir, self.label = KEYS[key]
        elif key in ("+", "=") and self.spinning():
            self.spin = min(self.spin + 0.05, self.max_ang)
        elif key in ("-", "_") and self.spinning():
            self.spin = max(self.spin - 0.05, 0.1)
        elif key in ("+", "="):
            self.speed = min(self.speed + self.step, self.max_speed)
        elif key in ("-", "_"):
            self.speed = max(self.speed - self.step, self.min_speed)
        elif key == "]":
            self.radius = min(self.radius + self.r_step, self.max_r)
        elif key == "[":
            self.radius = max(self.radius - self.r_step, self.min_r)
        elif key == " ":
            self.lin_dir, self.ang_dir, self.label = KEYS["s"]
        elif key == "x":
            return False
        else:
            return True
        self.publish()
        self.status()
        return True


def main():
    rclpy.init()
    node = Teleop()
    print(__doc__.split("Run (")[0])
    node.status()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        running = True
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if select.select([sys.stdin], [], [], 0.02)[0]:
                running = node.handle_key(sys.stdin.read(1).lower())
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.lin_dir = node.ang_dir = 0.0
        for _ in range(3):
            node.publish()
            time.sleep(0.02)
        print("\nStopped. Bye.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
