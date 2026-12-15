#!/usr/bin/env python3
# Copied unchanged from det.txt. (rover_supervisor replaces joystick_teleop on the robot; kept for reference.)
"""
Gamepad (Evofox One S / Xbox-style) teleop for the 4-wheel RobStride rover.
Reads sensor_msgs/Joy from ROS 2 `joy_node`, publishes geometry_msgs/Twist on /cmd_vel.

Default controls (Xbox/XInput layout):
    RB (hold)          DEADMAN - rover only moves while this is held
    Left stick up/down forward / reverse
    Right stick L/R    steer
                         * while driving: arc, full stick = tightest allowed turn
                           (radius = min_turn_radius, limited by max_angular)
                         * with the drive stick centred: slow spin in place
    D-pad up / down    increase / decrease speed scale (25 % steps)
    B                  emergency stop latch (rover stays stopped until Start is pressed)
    Start              clear the stop latch
    Releasing RB       stops the rover (the drive node ramps it down smoothly)

Safety:
    * Deadman released, e-stop latched, or no /joy message for `joy_timeout` s
      -> zero velocity is published.
    * The drive node's own cmd_timeout watchdog still protects you if this node dies.

Run (two terminals):
    sudo apt install ros-$ROS_DISTRO-joy
    ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0 -p deadzone:=0.05
    python3 robot_joystick_teleop.py

Do NOT run this together with robot_keyboard_teleop.py (both publish /cmd_vel).

Button/axis numbers differ between pads and between XInput / DInput mode.
If the controls are wrong, run with the mapping printer and press each control:
    python3 robot_joystick_teleop.py --ros-args -p print_mapping:=true
then set the indices, e.g.:
    python3 robot_joystick_teleop.py --ros-args -p axis_drive:=1 -p axis_steer:=3 -p button_deadman:=5
Switching the pad to its XInput mode (usually a button/switch on the pad) gives the
standard layout used here.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def shape(x, deadzone, expo):
    """Deadzone (rescaled so output starts from 0) + expo curve for fine control."""
    if abs(x) <= deadzone:
        return 0.0
    x = math.copysign((abs(x) - deadzone) / (1.0 - deadzone), x)
    return (1.0 - expo) * x + expo * x ** 3


class JoystickTeleop(Node):
    def __init__(self):
        super().__init__("robot_joystick_teleop")

        # ---- mapping (Xbox / XInput layout under Linux) ----
        self.declare_parameter("axis_drive", 1)        # left stick Y, up = +
        self.declare_parameter("axis_steer", 3)        # right stick X, left = +
        self.declare_parameter("axis_speed_dpad", 7)   # D-pad Y, up = +  (-1 disables)
        self.declare_parameter("button_deadman", 5)    # RB
        self.declare_parameter("button_estop", 1)      # B
        self.declare_parameter("button_clear", 7)      # Start
        self.declare_parameter("print_mapping", False)

        # ---- limits (match robot_drive_node) ----
        self.declare_parameter("max_linear", 0.4)          # m/s
        self.declare_parameter("max_angular", 0.4)         # rad/s while driving
        self.declare_parameter("min_turn_radius", 0.8)     # m
        self.declare_parameter("spin_max_angular", 0.4)    # rad/s
        self.declare_parameter("min_drive_speed", 0.05)    # m/s; slower than this counts as "stopped" -> spin
        self.declare_parameter("allow_spin", True)

        # ---- feel ----
        self.declare_parameter("stick_deadzone", 0.12)
        self.declare_parameter("expo", 0.3)                # 0 linear ... 1 very soft near centre
        self.declare_parameter("speed_scale", 0.5)         # starting scale
        self.declare_parameter("speed_scale_step", 0.25)
        self.declare_parameter("min_speed_scale", 0.25)
        # Match the keyboard teleop: stick direction = direction the rover's PATH curves,
        # so steering is flipped when reversing.
        self.declare_parameter("invert_steer_in_reverse", True)

        self.declare_parameter("joy_timeout", 0.5)         # s
        self.declare_parameter("publish_rate", 20.0)       # Hz

        g = lambda n: self.get_parameter(n).value
        self.ax_drive, self.ax_steer = int(g("axis_drive")), int(g("axis_steer"))
        self.ax_dpad = int(g("axis_speed_dpad"))
        self.b_dead, self.b_estop = int(g("button_deadman")), int(g("button_estop"))
        self.b_clear = int(g("button_clear"))
        self.print_mapping = bool(g("print_mapping"))

        self.max_lin = float(g("max_linear"))
        self.max_ang = float(g("max_angular"))
        self.min_radius = float(g("min_turn_radius"))
        self.spin_max = float(g("spin_max_angular"))
        self.min_drive = float(g("min_drive_speed"))
        self.allow_spin = bool(g("allow_spin"))

        self.dz = float(g("stick_deadzone"))
        self.expo = clamp(float(g("expo")), 0.0, 1.0)
        self.scale = clamp(float(g("speed_scale")), float(g("min_speed_scale")), 1.0)
        self.scale_step = float(g("speed_scale_step"))
        self.min_scale = float(g("min_speed_scale"))
        self.flip_rev = bool(g("invert_steer_in_reverse"))
        self.joy_timeout = float(g("joy_timeout"))

        self.joy = None
        self.last_joy_time = 0.0
        self.prev_buttons = []
        self.prev_axes = []
        self.dpad_prev = 0.0
        self.estop = False
        self.last_label = ""

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Joy, "joy", self._on_joy, 10)
        self.create_timer(1.0 / float(g("publish_rate")), self._tick)

        self.get_logger().info(
            "Joystick teleop ready. Hold the deadman button (RB) to drive. "
            f"Speed scale {self.scale:.0%}.")

    # ------------------------------------------------------------ input
    def _axis(self, msg, i):
        return float(msg.axes[i]) if 0 <= i < len(msg.axes) else 0.0

    def _button(self, msg, i):
        return bool(msg.buttons[i]) if 0 <= i < len(msg.buttons) else False

    def _on_joy(self, msg: Joy):
        self.joy = msg
        self.last_joy_time = time.monotonic()

        if self.print_mapping:
            self._print_changes(msg)

        # e-stop latch
        if self._button(msg, self.b_estop):
            if not self.estop:
                self.get_logger().warn("EMERGENCY STOP latched. Press Start to clear.")
            self.estop = True
        if self._button(msg, self.b_clear) and self.estop:
            self.estop = False
            self.get_logger().info("E-stop cleared.")

        # speed scale on D-pad edge
        d = self._axis(msg, self.ax_dpad) if self.ax_dpad >= 0 else 0.0
        if d > 0.5 and self.dpad_prev <= 0.5:
            self.scale = min(1.0, self.scale + self.scale_step)
            self.get_logger().info(f"Speed scale {self.scale:.0%}")
        elif d < -0.5 and self.dpad_prev >= -0.5:
            self.scale = max(self.min_scale, self.scale - self.scale_step)
            self.get_logger().info(f"Speed scale {self.scale:.0%}")
        self.dpad_prev = d

    def _print_changes(self, msg):
        if len(self.prev_buttons) != len(msg.buttons):
            self.prev_buttons = [0] * len(msg.buttons)
        if len(self.prev_axes) != len(msg.axes):
            self.prev_axes = [0.0] * len(msg.axes)
        for i, (b, pb) in enumerate(zip(msg.buttons, self.prev_buttons)):
            if b != pb:
                print(f"button[{i}] -> {b}")
        for i, (a, pa) in enumerate(zip(msg.axes, self.prev_axes)):
            if abs(a - pa) > 0.3:
                print(f"axis[{i}] -> {a:+.2f}")
        self.prev_buttons = list(msg.buttons)
        self.prev_axes = list(msg.axes)

    # ------------------------------------------------------------ command
    def _compute(self):
        """Return (linear m/s, angular rad/s, label)."""
        msg = self.joy
        drive = shape(self._axis(msg, self.ax_drive), self.dz, self.expo)
        steer = shape(self._axis(msg, self.ax_steer), self.dz, self.expo)

        lin = drive * self.max_lin * self.scale
        if abs(lin) < self.min_drive:
            lin = 0.0

        if lin == 0.0:
            if self.allow_spin and steer != 0.0:
                return 0.0, steer * self.spin_max * self.scale, "SPIN"
            return 0.0, 0.0, "IDLE"

        # arc: full stick = tightest turn allowed (radius >= min_turn_radius)
        yaw_max = min(self.max_ang, abs(lin) / self.min_radius)
        if lin < 0 and self.flip_rev:
            steer = -steer
        return lin, steer * yaw_max, "DRIVE"

    def _tick(self):
        now = time.monotonic()
        t = Twist()
        label = "STOP"

        if self.joy is None:
            pass
        elif now - self.last_joy_time > self.joy_timeout:
            label = "NO JOY SIGNAL"
        elif self.estop:
            label = "E-STOP"
        elif not self._button(self.joy, self.b_dead):
            label = "DEADMAN RELEASED"
        else:
            lin, ang, label = self._compute()
            t.linear.x, t.angular.z = lin, ang

        self.pub.publish(t)

        if label != self.last_label:
            if label in ("NO JOY SIGNAL", "E-STOP"):
                self.get_logger().warn(label)
            self.last_label = label

    # ------------------------------------------------------------ shutdown
    def stop(self):
        for _ in range(3):
            self.pub.publish(Twist())
            time.sleep(0.02)


def main():
    rclpy.init()
    node = JoystickTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
