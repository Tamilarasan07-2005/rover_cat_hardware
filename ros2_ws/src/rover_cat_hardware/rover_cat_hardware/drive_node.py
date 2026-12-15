#!/usr/bin/env python3
# Copied unchanged from det.txt (robot_drive_node.py). Parameters: config/hardware.yaml.
"""
4-wheel skid-steer drive node for RobStride RS01 motors over SocketCAN,
tuned for rough / sandy ground.

Two ways to turn:
  * arc  (linear.x != 0)  radius limited to at least `min_turn_radius`
  * spin (linear.x == 0)  rotate in place with its own gentler limits
The rover comes to a stop before changing between driving and spinning.
If wheel torque stays above `spin_torque_limit` while spinning, the spin is
stopped until a stop command is received.

Motor IDs: 1 = front right, 2 = front left, 3 = back left, 4 = back right.

Subscribes:  /cmd_vel              geometry_msgs/Twist
Publishes:   /odom                 nav_msgs/Odometry (pose.position.x = signed distance)
             /distance_travelled   std_msgs/Float64  (total path length, m)
Services:    /reset_odom           std_srvs/Empty

Safety:
  * no /cmd_vel for `cmd_timeout` s      -> ramp to a stop
  * motor fault / not running / silent   -> all wheels commanded to 0
  * node or CAN link dies                -> motor-side CAN timeout disables motors
After a fault, fix the cause (power-cycle if it persists) and restart the node.

CAN (SLCAN adapter):
    sudo slcand -o -c -s8 /dev/ttyACM0 can0
    sudo ip link set can0 up
    sudo ip link set can0 txqueuelen 100
Run:
    python3 robot_drive_node.py --ros-args -p track_width:=<measured, m>
"""

import math
import struct
import sys
import threading
import time

import can
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64
from std_srvs.srv import Empty

# Protocol
COMM_FEEDBACK = 2
COMM_ENABLE = 3
COMM_STOP = 4
COMM_WRITE = 18

RUN_MODE = 0x7005
SPD_REF = 0x700A
LIMIT_CUR = 0x7018
SPD_KP = 0x701F       # motor default 6
SPD_KI = 0x7020       # motor default 0.02
ACC_RAD = 0x7022      # speed-mode acceleration, rad/s^2
CAN_TIMEOUT = 0x7028  # uint32, 20000 = 1 s, 0 = disabled
MODE_SPEED = 2
STATE_RUN = 2

# RS01 telemetry scaling
P_MAX = 4 * math.pi
V_MAX = 44.0
T_MAX = 17.0

FAULT_NAMES = {
    0: "undervoltage",
    1: "overcurrent",
    2: "overtemperature",
    3: "magnetic encoder fault",
    4: "stall overload",
    5: "not calibrated",
}
STATE_NAMES = {0: "reset", 1: "calibration", 2: "run"}

# Index into motor_ids: [FR, FL, BL, BR]
RIGHT = (0, 3)
LEFT = (1, 2)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def u16_to_float(x, lo, hi):
    return lo + x * (hi - lo) / 65535.0


class SCurve:
    """Velocity ramp with limited acceleration and limited jerk."""

    def __init__(self, accel, decel, jerk):
        self.accel, self.decel, self.jerk = accel, decel, jerk
        self.v = 0.0
        self.a = 0.0

    def reset(self):
        self.v = self.a = 0.0

    def step(self, target, dt):
        err = target - self.v
        limit = self.decel if self.v * err < 0 else self.accel
        # sqrt term eases off the acceleration before reaching the target
        want = min(limit, math.sqrt(2.0 * self.jerk * abs(err)), abs(err) / dt)
        want = math.copysign(want, err)
        self.a += clamp(want - self.a, -self.jerk * dt, self.jerk * dt)
        self.v += self.a * dt
        if abs(target - self.v) <= self.jerk * dt * dt and abs(self.a) <= 2 * self.jerk * dt:
            self.v, self.a = target, 0.0
        return self.v


class RobotDriveNode(Node):
    def __init__(self):
        super().__init__("robot_drive_node")

        # ---- parameters ----
        defaults = {
            "interface": "socketcan",
            "channel": "can0",
            "bitrate": 1_000_000,          # non-socketcan only
            "host_id": 0xFF,
            "motor_ids": [1, 2, 3, 4],     # FR, FL, BL, BR
            "motor_signs": [1, -1, -1, 1],
            "wheel_radius": 0.10,          # m
            "track_width": 0.40,           # m, centre-to-centre (MEASURE; not tyre width)
            "turn_scale": 1.5,             # skid-steer slip compensation (tune)
            "max_linear": 0.4,             # m/s
            "max_angular": 0.4,            # rad/s
            "min_turn_radius": 0.8,        # m, smallest requested arc
            "allow_spin": True,
            "spin_max_angular": 0.4,       # rad/s
            "spin_accel": 0.25,            # rad/s^2
            "spin_decel": 0.5,             # rad/s^2
            "spin_jerk": 0.5,              # rad/s^3
            "spin_torque_limit": 12.0,     # Nm per wheel; 0 disables
            "spin_torque_time": 0.3,       # s above limit before stopping
            "linear_accel": 0.4,           # m/s^2
            "linear_decel": 0.8,           # m/s^2
            "linear_jerk": 1.5,            # m/s^3
            "angular_accel": 0.5,          # rad/s^2
            "angular_decel": 1.0,          # rad/s^2
            "angular_jerk": 2.0,           # rad/s^3
            "max_wheel_speed": 10.0,       # rad/s
            "current_limit": 16.0,         # A peak (rated 7, max 23)
            "acceleration": 20.0,          # rad/s^2, motor-side backstop
            "speed_kp": -1.0,              # <0 keeps motor value
            "speed_ki": -1.0,              # <0 keeps motor value
            "cmd_timeout": 0.5,            # s
            "motor_can_timeout": 1.0,      # s
            "temp_warn": 75.0,             # deg C
            "temp_stop": 90.0,             # deg C
            "control_rate": 50.0,          # Hz
            "odom_rate": 20.0,             # Hz
            "odom_frame": "odom",
            "base_frame": "base_link",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def p(name):
            return self.get_parameter(name).value

        self.ids = [int(x) for x in p("motor_ids")]
        self.signs = [int(x) for x in p("motor_signs")]
        if len(self.ids) != 4 or len(self.signs) != 4:
            self.get_logger().error("motor_ids and motor_signs need exactly 4 entries")
            sys.exit(1)
        self.host_id = int(p("host_id"))
        self.radius = float(p("wheel_radius"))
        self.track = float(p("track_width"))
        self.turn_scale = float(p("turn_scale"))
        self.max_lin = float(p("max_linear"))
        self.max_ang = float(p("max_angular"))
        self.min_radius = float(p("min_turn_radius"))
        self.max_w = float(p("max_wheel_speed"))
        self.cur_limit = float(p("current_limit"))
        self.accel = float(p("acceleration"))
        self.spd_kp = float(p("speed_kp"))
        self.spd_ki = float(p("speed_ki"))
        self.cmd_timeout = float(p("cmd_timeout"))
        self.temp_warn = float(p("temp_warn"))
        self.temp_stop = float(p("temp_stop"))
        self.odom_frame = p("odom_frame")
        self.base_frame = p("base_frame")
        self.idx_of = {mid: i for i, mid in enumerate(self.ids)}

        self.allow_spin = bool(p("allow_spin"))
        self.spin_max = float(p("spin_max_angular"))
        self.spin_limits = (float(p("spin_accel")), float(p("spin_decel")),
                            float(p("spin_jerk")))
        self.arc_limits = (float(p("angular_accel")), float(p("angular_decel")),
                           float(p("angular_jerk")))
        self.torque_limit = float(p("spin_torque_limit"))
        self.torque_time = float(p("spin_torque_time"))
        self.spinning = False
        self.tripped = False
        self.over_since = None
        self.peak_torque = 0.0

        self.lin_ramp = SCurve(float(p("linear_accel")), float(p("linear_decel")),
                               float(p("linear_jerk")))
        self.ang_ramp = SCurve(float(p("angular_accel")), float(p("angular_decel")),
                               float(p("angular_jerk")))

        # ---- state shared with the CAN receive thread ----
        self.lock = threading.Lock()
        self.angle = [0.0] * 4
        self.last_raw = [None] * 4
        self.vel = [0.0] * 4
        self.temp = [0.0] * 4
        self.torque = [0.0] * 4
        self.last_rx = [0.0] * 4
        self.last_status = [None] * 4

        # ---- odometry / command state ----
        self.origin = None
        self.prev_dist = None
        self.path = 0.0
        self.cmd = (0.0, 0.0)
        self.last_cmd_time = 0.0
        self.last_loop = time.monotonic()

        # ---- CAN ----
        kwargs = {"interface": p("interface"), "channel": p("channel")}
        if kwargs["interface"] != "socketcan":
            kwargs["bitrate"] = int(p("bitrate"))
        try:
            self.bus = can.Bus(**kwargs)
        except Exception as e:
            self.get_logger().error(f"Failed to open CAN interface: {e}")
            sys.exit(1)

        self.running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

        for mid in self.ids:
            self._init_motor(mid)
        # Arm the motor watchdog only after every motor is set up
        ticks = int(float(p("motor_can_timeout")) * 20000)
        for mid in self.ids:
            self._write_u32(mid, CAN_TIMEOUT, ticks)
            self._write_float(mid, SPD_REF, 0.0)
            time.sleep(0.005)
        self.get_logger().info("All motor setup commands sent.")

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.dist_pub = self.create_publisher(Float64, "distance_travelled", 10)
        self.create_service(Empty, "reset_odom", self._on_reset_odom)
        self.create_timer(1.0 / float(p("control_rate")), self._control_loop)
        self.create_timer(1.0 / float(p("odom_rate")), self._publish_odom)

    # ------------------------------------------------------------------ CAN
    def _send(self, comm, data, motor_id):
        arb = (comm << 24) | ((self.host_id & 0xFFFF) << 8) | (motor_id & 0xFF)
        self.bus.send(can.Message(arbitration_id=arb, data=data, is_extended_id=True),
                      timeout=0.005)

    def _write_float(self, motor_id, index, value):
        self._send(COMM_WRITE, struct.pack("<HHf", index, 0, float(value)), motor_id)

    def _write_u8(self, motor_id, index, value):
        self._send(COMM_WRITE, struct.pack("<HHB3x", index, 0, int(value)), motor_id)

    def _write_u32(self, motor_id, index, value):
        self._send(COMM_WRITE, struct.pack("<HHI", index, 0, int(value)), motor_id)

    def _init_motor(self, mid):
        steps = [
            lambda: self._send(COMM_STOP, bytes(8), mid),
            lambda: self._write_u32(mid, CAN_TIMEOUT, 0),
            lambda: self._write_u8(mid, RUN_MODE, MODE_SPEED),
            lambda: self._send(COMM_ENABLE, bytes(8), mid),
            lambda: self._write_float(mid, LIMIT_CUR, self.cur_limit),
            lambda: self._write_float(mid, ACC_RAD, self.accel),
            lambda: self._write_float(mid, SPD_REF, 0.0),
        ]
        if self.spd_kp >= 0:
            steps.append(lambda: self._write_float(mid, SPD_KP, self.spd_kp))
        if self.spd_ki >= 0:
            steps.append(lambda: self._write_float(mid, SPD_KI, self.spd_ki))
        for step in steps:
            step()
            time.sleep(0.02)

    def _rx_loop(self):
        while self.running:
            try:
                msg = self.bus.recv(timeout=0.05)
            except Exception as e:
                self.get_logger().warn(f"CAN recv error: {e}")
                time.sleep(0.1)
                continue
            if msg is None or not msg.is_extended_id or len(msg.data) < 8:
                continue
            arb = msg.arbitration_id
            if ((arb >> 24) & 0x1F) != COMM_FEEDBACK:
                continue
            mid = (arb >> 8) & 0xFF
            idx = self.idx_of.get(mid)
            if idx is None:
                continue

            fault = (arb >> 16) & 0x3F
            state = (arb >> 22) & 0x3
            pos_u, vel_u, tq_u, temp_u = struct.unpack(">HHHH", bytes(msg.data[:8]))
            pos = u16_to_float(pos_u, -P_MAX, P_MAX)

            with self.lock:
                last = self.last_raw[idx]
                if last is not None:
                    d = pos - last
                    if d > P_MAX:
                        d -= 2 * P_MAX
                    elif d < -P_MAX:
                        d += 2 * P_MAX
                    self.angle[idx] += d
                self.last_raw[idx] = pos
                self.vel[idx] = u16_to_float(vel_u, -V_MAX, V_MAX)
                self.temp[idx] = temp_u / 10.0
                self.torque[idx] = u16_to_float(tq_u, -T_MAX, T_MAX)
                self.last_rx[idx] = time.monotonic()
                status = (state, fault)
                changed = status != self.last_status[idx]
                self.last_status[idx] = status

            if changed:
                names = [n for b, n in FAULT_NAMES.items() if fault & (1 << b)]
                if names:
                    self.get_logger().warn(f"Motor {mid}: FAULT {', '.join(names)}")
                else:
                    self.get_logger().info(f"Motor {mid}: state={STATE_NAMES.get(state, state)}")

    # ------------------------------------------------------------------ control
    def _on_cmd_vel(self, msg: Twist):
        lin, ang = msg.linear.x, msg.angular.z
        if not (math.isfinite(lin) and math.isfinite(ang)):
            return
        self.cmd = (clamp(lin, -self.max_lin, self.max_lin),
                    clamp(ang, -self.max_ang, self.max_ang))
        self.last_cmd_time = time.monotonic()

    def _problem(self, now):
        """Return why the robot must be held still, or None."""
        with self.lock:
            for i, mid in enumerate(self.ids):
                if now - self.last_rx[i] > 0.5:
                    return f"motor {mid} not responding"
                state, fault = self.last_status[i]
                if fault or state != STATE_RUN:
                    return f"motor {mid} fault or not in run state"
                if self.temp[i] >= self.temp_stop:
                    return f"motor {mid} too hot ({self.temp[i]:.0f} C)"
            hottest = max(self.temp)
        if hottest >= self.temp_warn:
            self.get_logger().warn(f"Motor temperature {hottest:.0f} C",
                                   throttle_duration_sec=5.0)
        return None

    def _limit_turn(self, ang, lin):
        """Cap yaw rate so the requested turn radius is >= min_turn_radius."""
        if self.min_radius <= 0:
            return ang
        limit = abs(lin) / self.min_radius
        return clamp(ang, -limit, limit)

    def _set_ang_limits(self, limits):
        r = self.ang_ramp
        r.accel, r.decel, r.jerk = limits

    def _check_spin_torque(self, now):
        with self.lock:
            tq = max(abs(t) for t in self.torque)
        self.peak_torque = max(self.peak_torque, tq)
        if self.torque_limit <= 0 or tq < self.torque_limit:
            self.over_since = None
        elif self.over_since is None:
            self.over_since = now
        elif now - self.over_since >= self.torque_time and not self.tripped:
            self.tripped = True
            self.get_logger().warn(
                f"Spin stopped: wheel torque {tq:.1f} Nm. Press stop, then check the ground.")

    def _motion(self, target_lin, target_ang, now, dt):
        """Return ramped (linear, angular), never mixing a spin with driving."""
        if target_lin == 0.0 and target_ang == 0.0:
            self.tripped = False
        want_spin = self.allow_spin and abs(target_lin) < 1e-3 and abs(target_ang) > 1e-3

        if want_spin and not self.spinning:
            if abs(self.lin_ramp.v) < 1e-3:       # stopped: safe to start spinning
                self.lin_ramp.reset()
                self.ang_ramp.reset()
                self.spinning = True
                self.peak_torque = 0.0
                self.over_since = None
            else:                                 # still driving: stop first
                target_ang = 0.0

        if self.spinning:
            self._set_ang_limits(self.spin_limits)
            self._check_spin_torque(now)
            goal = clamp(target_ang, -self.spin_max, self.spin_max)
            if not want_spin or self.tripped:
                goal = 0.0
            ang = self.ang_ramp.step(goal, dt)
            if not want_spin and abs(ang) < 1e-3:
                self.ang_ramp.reset()
                self.spinning = False
                self.get_logger().info(f"Spin peak wheel torque {self.peak_torque:.1f} Nm")
            return 0.0, ang

        self._set_ang_limits(self.arc_limits)
        lin = self.lin_ramp.step(target_lin, dt)
        target_ang = self._limit_turn(target_ang, lin)
        ang = self._limit_turn(self.ang_ramp.step(target_ang, dt), lin)
        self.ang_ramp.v = ang  # keep the ramp in step with what is sent
        return lin, ang

    def _control_loop(self):
        now = time.monotonic()
        dt = clamp(now - self.last_loop, 0.001, 0.05)
        self.last_loop = now

        problem = self._problem(now)
        if problem:
            self.get_logger().warn(f"Holding: {problem}", throttle_duration_sec=2.0)
            self.lin_ramp.reset()
            self.ang_ramp.reset()
            self.spinning = False
            w_left = w_right = 0.0
        else:
            fresh = now - self.last_cmd_time <= self.cmd_timeout
            target_lin, target_ang = self.cmd if fresh else (0.0, 0.0)
            lin, ang = self._motion(target_lin, target_ang, now, dt)

            half = ang * self.track * self.turn_scale / 2.0
            w_left = (lin - half) / self.radius
            w_right = (lin + half) / self.radius
            # scale both sides together so the turn radius is preserved
            scale = min(1.0, self.max_w / max(abs(w_left), abs(w_right), 1e-9))
            w_left *= scale
            w_right *= scale

        for i, mid in enumerate(self.ids):
            w = w_right if i in RIGHT else w_left
            try:
                self._write_float(mid, SPD_REF, w * self.signs[i])
            except can.CanError as e:
                self.get_logger().warn(f"CAN send failed (motor {mid}): {e}",
                                       throttle_duration_sec=1.0)

    # ------------------------------------------------------------------ odometry
    def _on_reset_odom(self, request, response):
        self.origin = None
        self.prev_dist = None
        self.path = 0.0
        self.get_logger().info("Odometry reset.")
        return response

    def _publish_odom(self):
        with self.lock:
            if any(r is None for r in self.last_raw):
                return
            dist = [self.angle[i] * self.signs[i] * self.radius for i in range(4)]
            spd = [self.vel[i] * self.signs[i] * self.radius for i in range(4)]

        raw = sum(dist) / 4.0
        if self.origin is None:
            self.origin = raw
        forward = raw - self.origin
        if self.prev_dist is None:
            self.prev_dist = forward
        self.path += abs(forward - self.prev_dist)
        self.prev_dist = forward

        v_l = sum(spd[i] for i in LEFT) / len(LEFT)
        v_r = sum(spd[i] for i in RIGHT) / len(RIGHT)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = forward
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = (v_l + v_r) / 2.0
        odom.twist.twist.angular.z = (v_r - v_l) / (self.track * self.turn_scale)
        self.odom_pub.publish(odom)
        self.dist_pub.publish(Float64(data=float(self.path)))

    # ------------------------------------------------------------------ shutdown
    def destroy_node(self):
        self.running = False
        if hasattr(self, "rx_thread"):
            self.rx_thread.join(timeout=0.5)
        if hasattr(self, "bus"):
            for comm in (None, COMM_STOP):
                for mid in self.ids:
                    try:
                        if comm is None:
                            self._write_float(mid, SPD_REF, 0.0)
                        else:
                            self._send(comm, bytes(8), mid)
                    except Exception:
                        pass
                time.sleep(0.05)
            self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotDriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
