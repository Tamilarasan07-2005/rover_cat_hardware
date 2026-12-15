#!/usr/bin/env python3
"""
bucket_driver: /bucket_lift/cmd_pos + /bucket_tilt/cmd_pos (radians, same meaning as the
Gazebo joints) -> ESP32 over USB serial (linear actuator = lift, servo = tilt).

ASSUMPTION (no ESP32 code was provided): the ESP32 runs firmware/esp32_bucket/esp32_bucket.ino
from this package, which speaks this line protocol at 115200 baud:

    Jetson -> ESP32   "L <0-1000>\\n"   actuator target, permille of stroke (0 = fully retracted)
                      "T <deg>\\n"      servo target angle (0-180)
                      "S\\n"            stop the actuator now
                      (any line is also a heartbeat: the ESP32 stops the actuator after 1 s of silence)
    ESP32 -> Jetson   "ST <pos_permille> <servo_deg> <moving 0/1> <homed 0/1>\\n"  at 10 Hz

If your ESP32 already has its own protocol, change only _send_targets() / _parse() below.

Mapping (config/hardware.yaml):
    lift rad  -> actuator permille: linear between (lift_min_rad -> lift_permille_at_min)
                                               and (lift_max_rad -> lift_permille_at_max)
                (URDF: bucket goes UP when the piston RETRACTS, so up = smaller permille by default)
    tilt rad  -> servo deg = tilt_center_deg + tilt_sign * deg(tilt) * tilt_gear

Publishes  /bucket/state   std_msgs/String JSON  {connected, lift, tilt, lift_cmd, tilt_cmd, reached, ...}
           /joint_states   sensor_msgs/JointState (bucket joints from the ESP32 report, wheels 0)
                           -> robot_state_publisher -> RViz, and the Gazebo twin on the laptop
"""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

try:
    import serial
except ImportError:  # checked at runtime so the node still imports for tests
    serial = None

WHEEL_JOINTS = ['left_front_wheel_joint', 'left_rear_wheel_joint',
                'right_front_wheel_joint', 'right_rear_wheel_joint']


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def lin_map(x, x0, x1, y0, y1):
    if abs(x1 - x0) < 1e-9:
        return y0
    return y0 + (x - x0) * (y1 - y0) / (x1 - x0)


class BucketDriver(Node):
    def __init__(self):
        super().__init__('bucket_driver')
        d = self.declare_parameter
        d('port', '/dev/rover_esp32')
        d('baud', 115200)
        d('send_rate', 10.0)
        d('lift_min_rad', -0.15)
        d('lift_max_rad', 0.70)
        d('lift_permille_at_min', 1000)    # bucket lowest = actuator fully extended (ASSUMPTION)
        d('lift_permille_at_max', 0)       # bucket highest = actuator fully retracted
        d('lift_tolerance_permille', 25)   # "reached" band
        d('tilt_min_rad', -0.60)
        d('tilt_max_rad', 0.60)
        d('tilt_center_deg', 90.0)         # servo angle when tilt = 0 rad (ASSUMPTION - set on the robot)
        d('tilt_sign', 1.0)                # -1 if positive tilt moves the lip the wrong way
        d('tilt_gear', 1.0)                # servo deg per bucket deg (linkage ratio)
        d('servo_min_deg', 0.0)
        d('servo_max_deg', 180.0)
        d('tilt_tolerance_deg', 3.0)
        d('report_timeout', 1.0)           # s without an ST line -> not connected
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.lift_cmd = None
        self.tilt_cmd = None
        self.state = None                  # (t, pos_permille, servo_deg, moving, homed)
        self.ser = None
        self.lock = threading.Lock()
        self.running = True

        self.create_subscription(Float64, '/bucket_lift/cmd_pos', self.on_lift, 10)
        self.create_subscription(Float64, '/bucket_tilt/cmd_pos', self.on_tilt, 10)
        self.state_pub = self.create_publisher(String, '/bucket/state', 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(1.0 / float(g('send_rate')), self.tick)
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()
        if serial is None:
            self.get_logger().error('python3-serial is missing - install it in the image')

    # ------------------------------------------------------------------ mapping
    def lift_to_permille(self, rad):
        g = self.g
        rad = clamp(rad, g('lift_min_rad'), g('lift_max_rad'))
        return int(round(clamp(lin_map(rad, g('lift_min_rad'), g('lift_max_rad'),
                                       g('lift_permille_at_min'), g('lift_permille_at_max')), 0, 1000)))

    def permille_to_lift(self, pm):
        g = self.g
        return lin_map(pm, g('lift_permille_at_min'), g('lift_permille_at_max'),
                       g('lift_min_rad'), g('lift_max_rad'))

    def tilt_to_deg(self, rad):
        g = self.g
        rad = clamp(rad, g('tilt_min_rad'), g('tilt_max_rad'))
        deg = g('tilt_center_deg') + g('tilt_sign') * math.degrees(rad) * g('tilt_gear')
        return clamp(deg, g('servo_min_deg'), g('servo_max_deg'))

    def deg_to_tilt(self, deg):
        g = self.g
        return math.radians((deg - g('tilt_center_deg')) / (g('tilt_sign') * g('tilt_gear')))

    # ------------------------------------------------------------------ serial
    def _open(self):
        if serial is None:
            return False
        try:
            self.ser = serial.Serial(self.g('port'), int(self.g('baud')), timeout=0.1)
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.get_logger().info('ESP32 connected on %s' % self.g('port'))
            return True
        except Exception as e:  # noqa: BLE001
            self.ser = None
            self.get_logger().warn('ESP32 not available on %s (%s) - retrying' % (self.g('port'), e),
                                   throttle_duration_sec=10.0)
            return False

    def _write(self, line):
        with self.lock:
            if self.ser is None and not self._open():
                return
            try:
                self.ser.write((line + '\n').encode())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn('ESP32 write failed: %s' % e, throttle_duration_sec=5.0)
                self._close()

    def _close(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:  # noqa: BLE001
            pass
        self.ser = None

    def _parse(self, line):
        parts = line.split()
        if len(parts) >= 5 and parts[0] == 'ST':
            try:
                self.state = (time.monotonic(), int(parts[1]), float(parts[2]), parts[3] == '1', parts[4] == '1')
            except ValueError:
                pass
        elif parts and parts[0] in ('ERR', 'INFO'):
            self.get_logger().info('ESP32: %s' % line)

    def _rx_loop(self):
        while self.running:
            ser = self.ser
            if ser is None:
                time.sleep(0.2)
                continue
            try:
                raw = ser.readline()
            except Exception:  # noqa: BLE001
                with self.lock:
                    self._close()
                continue
            if raw:
                self._parse(raw.decode(errors='ignore').strip())

    def _send_targets(self):
        if self.lift_cmd is not None:
            self._write('L %d' % self.lift_to_permille(self.lift_cmd))
        if self.tilt_cmd is not None:
            self._write('T %.1f' % self.tilt_to_deg(self.tilt_cmd))
        if self.lift_cmd is None and self.tilt_cmd is None:
            self._write('P')   # heartbeat only

    # ------------------------------------------------------------------ ROS
    def on_lift(self, msg):
        if math.isfinite(msg.data):
            self.lift_cmd = msg.data

    def on_tilt(self, msg):
        if math.isfinite(msg.data):
            self.tilt_cmd = msg.data

    def tick(self):
        self._send_targets()
        g = self.g
        now = time.monotonic()
        st = self.state
        connected = st is not None and now - st[0] < g('report_timeout')
        lift = tilt = None
        reached = False
        if connected:
            _, pm, deg, moving, homed = st
            lift, tilt = self.permille_to_lift(pm), self.deg_to_tilt(deg)
            lift_ok = self.lift_cmd is None or abs(pm - self.lift_to_permille(self.lift_cmd)) <= g('lift_tolerance_permille')
            tilt_ok = self.tilt_cmd is None or abs(deg - self.tilt_to_deg(self.tilt_cmd)) <= g('tilt_tolerance_deg')
            reached = lift_ok and tilt_ok and not moving
        self.state_pub.publish(String(data=json.dumps({
            'connected': connected, 'lift': lift, 'tilt': tilt, 'lift_cmd': self.lift_cmd,
            'tilt_cmd': self.tilt_cmd, 'reached': reached,
            'homed': bool(st[4]) if connected else None})))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['bucket_lift_joint', 'bucket_tilt_joint'] + WHEEL_JOINTS
        lift_v = lift if lift is not None else (self.lift_cmd or 0.0)
        tilt_v = tilt if tilt is not None else (self.tilt_cmd or 0.0)
        js.position = [float(lift_v), float(tilt_v)] + [0.0] * len(WHEEL_JOINTS)
        self.js_pub.publish(js)

    def destroy_node(self):
        self.running = False
        try:
            self._write('S')
        except Exception:  # noqa: BLE001
            pass
        self._close()
        super().destroy_node()


def main():
    rclpy.init()
    node = BucketDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
