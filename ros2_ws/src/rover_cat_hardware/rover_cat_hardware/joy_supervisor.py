#!/usr/bin/env python3
"""
rover_supervisor: joystick teleop + mode switching + excavation/dump automation +
command multiplexer.  It is the ONLY node that publishes /cmd_vel and the bucket
commands, so manual driving, the automation sequences and the full-autonomy mission
can never fight over the motors.

Manual driving is your robot_joystick_teleop.py logic (same parameters, same feel).

Default controls (Xbox / XInput layout as reported by joy_linux):
    RB (hold)            DEADMAN for driving
    Left stick Y         forward / reverse
    Right stick X        steer (arc while driving, slow spin with the drive stick centred)
    D-pad up / down      speed scale +/- 25 %
    LB (hold) + D-pad    bucket: up/down = lift, left/right = tilt (manual bucket)
    LB + A / X / Y       bucket presets: travel / dig (lowered) / dump (raised + tipped)

    Y                    AUTO-EXCAVATE here   (rule book: Excavation automation, 75 pts)
    X                    AUTO-DUMP here       (rule book: Dump automation, 50 pts)
    A                    FULL AUTONOMY        (mission: travel, dig, return, dump, repeat)
    B                    E-STOP latch (all modes; everything stops)
    Start                clear the E-STOP latch
    Back                 abort the automation / autonomy and return to manual

Automation buttons only act when the rover is in MANUAL, the deadman is released
and the sticks are centred, so a bumped button while driving does nothing.
After an automation finishes, the rover stays still in MANUAL: tell the judges you
are going back to remote control, then drive again.

Topics
  in   /joy                     sensor_msgs/Joy (joy_linux on the laptop or the Jetson)
       /odom                    nav_msgs/Odometry (fused wheel + IMU) - used by the sequences
       /bucket/state            std_msgs/String JSON from bucket_driver ({"reached": bool, ...})
       /auto/cmd_vel            geometry_msgs/Twist from mission_controller (remapped)
       /auto/bucket_lift/cmd_pos, /auto/bucket_tilt/cmd_pos  std_msgs/Float64 (remapped)
       /mission/state           std_msgs/String JSON from mission_controller
  out  /cmd_vel                 -> robot_drive_node
       /bucket_lift/cmd_pos, /bucket_tilt/cmd_pos (rad, same meaning as the simulation)
       /rover/mode              std_msgs/String JSON (mode, step, e-stop, speed scale ...)
  srv  /rover/estop, /rover/clear_estop, /rover/auto_dig, /rover/auto_dump,
       /rover/autonomy, /rover/abort   (std_srvs/Trigger - same as the buttons)
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from rover_cat_hardware.sequences import DEFAULTS as SEQ_DEFAULTS
from rover_cat_hardware.sequences import StepRunner, dig_steps, dump_steps

MANUAL, AUTO_DIG, AUTO_DUMP, AUTONOMY, ESTOP = 'MANUAL', 'AUTO_DIG', 'AUTO_DUMP', 'AUTONOMY', 'ESTOP'


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def shape(x, deadzone, expo):
    """Deadzone (rescaled so output starts from 0) + expo curve (from robot_joystick_teleop.py)."""
    if abs(x) <= deadzone:
        return 0.0
    x = math.copysign((abs(x) - deadzone) / (1.0 - deadzone), x)
    return (1.0 - expo) * x + expo * x ** 3


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Supervisor(Node):
    def __init__(self):
        super().__init__('rover_supervisor')
        d = self.declare_parameter
        # ---- mapping (joy_linux, Xbox/XInput) ----
        d('axis_drive', 1)
        d('axis_steer', 3)
        d('axis_dpad_x', 6)          # left = +1
        d('axis_dpad_y', 7)          # up = +1
        d('button_a', 0)
        d('button_b', 1)
        d('button_x', 2)
        d('button_y', 3)
        d('button_lb', 4)
        d('button_rb', 5)
        d('button_back', 6)
        d('button_start', 7)
        d('print_mapping', False)
        # ---- driving limits (match robot_drive_node / your joystick teleop) ----
        d('max_linear', 0.4)
        d('max_angular', 0.4)
        d('min_turn_radius', 0.8)
        d('spin_max_angular', 0.4)
        d('min_drive_speed', 0.05)
        d('allow_spin', True)
        d('stick_deadzone', 0.12)
        d('expo', 0.3)
        d('speed_scale', 0.5)
        d('speed_scale_step', 0.25)
        d('min_speed_scale', 0.25)
        d('invert_steer_in_reverse', True)
        d('joy_timeout', 0.5)
        d('auto_cmd_timeout', 0.5)
        d('publish_rate', 20.0)
        # ---- manual bucket ----
        d('lift_min', -0.15)          # rad, URDF bucket_lift_joint limits
        d('lift_max', 0.70)
        d('tilt_min', -0.60)
        d('tilt_max', 0.60)
        d('lift_rate', 0.25)          # rad/s while the D-pad is held
        d('tilt_rate', 0.6)
        d('dig_pose_lift', -0.05)
        d('dig_pose_tilt', -0.20)
        # ---- automation sequences (same names as config/autonomy.yaml) ----
        for k, v in SEQ_DEFAULTS.items():
            d(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.seq_params = {k: g(k) for k in SEQ_DEFAULTS}
        self.scale = clamp(float(g('speed_scale')), float(g('min_speed_scale')), 1.0)
        self.mode = MANUAL
        self.estop = False
        self.runner = None
        self.message = 'ready'
        self.joy = None
        self.joy_t = 0.0
        self.prev_buttons = []
        self.prev_axes = []
        self.dpad_prev = 0.0
        self.odom = None              # (t, (x, y), yaw)
        self.bucket_reached = True
        self.bucket_state = {}
        self.auto_cmd = Twist()
        self.auto_cmd_t = 0.0
        self.auto_lift = None
        self.auto_tilt = None
        self.mission_state = {}
        self.auto_start_t = 0.0
        self.lift = float(g('travel_lift'))
        self.tilt = float(g('travel_tilt'))
        self.last_tick = time.monotonic()

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift_pub = self.create_publisher(Float64, '/bucket_lift/cmd_pos', 10)
        self.tilt_pub = self.create_publisher(Float64, '/bucket_tilt/cmd_pos', 10)
        self.mode_pub = self.create_publisher(String, '/rover/mode', 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/bucket/state', self.on_bucket, 10)
        self.create_subscription(Twist, '/auto/cmd_vel', self.on_auto_cmd, 10)
        self.create_subscription(Float64, '/auto/bucket_lift/cmd_pos', self.on_auto_lift, 10)
        self.create_subscription(Float64, '/auto/bucket_tilt/cmd_pos', self.on_auto_tilt, 10)
        self.create_subscription(String, '/mission/state', self.on_mission_state, 10)
        self.mission_start = self.create_client(Trigger, '/mission/start')
        self.mission_stop = self.create_client(Trigger, '/mission/stop')
        for name, fn in (('estop', self.do_estop), ('clear_estop', self.do_clear),
                         ('auto_dig', lambda: self.start_sequence(AUTO_DIG)),
                         ('auto_dump', lambda: self.start_sequence(AUTO_DUMP)),
                         ('autonomy', self.start_autonomy), ('abort', self.abort)):
            self.create_service(Trigger, '/rover/' + name, self._srv(fn))
        self.create_timer(1.0 / float(g('publish_rate')), self.tick)
        self.get_logger().info('rover_supervisor ready: MANUAL. Hold RB to drive. Y=auto-dig, X=auto-dump, '
                               'A=full autonomy, B=E-STOP, Start=clear, Back=abort.')

    # ------------------------------------------------------------------ helpers
    def _srv(self, fn):
        def cb(req, res):
            ok, msg = fn()
            res.success, res.message = bool(ok), msg
            return res
        return cb

    def _axis(self, i):
        m = self.joy
        return float(m.axes[i]) if m is not None and 0 <= i < len(m.axes) else 0.0

    def _btn(self, i, msg=None):
        m = msg or self.joy
        return bool(m.buttons[i]) if m is not None and 0 <= i < len(m.buttons) else False

    def _pressed(self, msg, i):
        """Rising edge of button i."""
        now = self._btn(i, msg)
        before = bool(self.prev_buttons[i]) if 0 <= i < len(self.prev_buttons) else False
        return now and not before

    def _sticks_idle(self):
        dz = float(self.g('stick_deadzone'))
        return (abs(self._axis(self.g('axis_drive'))) <= dz and abs(self._axis(self.g('axis_steer'))) <= dz
                and not self._btn(self.g('button_rb')))

    def _log_mode(self, text, warn=False):
        self.message = text
        # two call sites: rclpy refuses a different severity from the same call site
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def _call(self, client, label):
        if not client.service_is_ready():
            self._log_mode('%s: mission_controller not available' % label, warn=True)
            return False
        client.call_async(Trigger.Request())
        return True

    # ------------------------------------------------------------------ actions
    def do_estop(self):
        if not self.estop:
            self._log_mode('E-STOP latched (press Start to clear). This is a software stop; '
                           'the red E-STOP button on the robot is the real one.', warn=True)
        if self.mode == AUTONOMY:
            self._call(self.mission_stop, 'stop mission')
        self.estop, self.mode, self.runner = True, ESTOP, None
        return True, 'estop latched'

    def do_clear(self):
        if not self.estop:
            return False, 'not latched'
        self.estop, self.mode = False, MANUAL
        self._log_mode('E-STOP cleared - MANUAL')
        return True, 'cleared'

    def start_sequence(self, mode):
        if self.mode != MANUAL:
            return False, 'only from MANUAL (now %s)' % self.mode
        if self.odom is None:
            self._log_mode('%s refused: no /odom yet' % mode, warn=True)
            return False, 'no odom'
        p = dict(self.seq_params)
        steps = dig_steps(p) if mode == AUTO_DIG else dump_steps(p)
        label = 'AUTO-EXCAVATE' if mode == AUTO_DIG else 'AUTO-DUMP'
        self.runner = StepRunner(steps, label, p, self.lift, self.tilt)
        self.mode = mode
        self._log_mode('%s started - hands free!' % label)
        return True, '%s started' % label

    def start_autonomy(self):
        if self.mode != MANUAL:
            return False, 'only from MANUAL (now %s)' % self.mode
        if not self._call(self.mission_start, 'start mission'):
            return False, 'mission_controller not available'
        self.mode = AUTONOMY
        self.auto_cmd_t = 0.0
        self.auto_start_t = time.monotonic()
        self._log_mode('FULL AUTONOMY started - hands free!')
        return True, 'autonomy started'

    def abort(self):
        if self.mode == AUTONOMY:
            self._call(self.mission_stop, 'stop mission')
        if self.mode in (AUTO_DIG, AUTO_DUMP, AUTONOMY):
            self._log_mode('%s aborted - back to MANUAL (announce the failed attempt)' % self.mode, warn=True)
            self.mode, self.runner = MANUAL, None
            return True, 'aborted'
        return False, 'nothing to abort'

    # ------------------------------------------------------------------ callbacks
    def on_joy(self, msg):
        g = self.g
        self.joy = msg
        self.joy_t = time.monotonic()
        if g('print_mapping'):
            self._print_changes(msg)
        lb = self._btn(g('button_lb'), msg)

        if self._pressed(msg, g('button_b')):
            self.do_estop()
        elif self._pressed(msg, g('button_start')):
            self.do_clear()
        elif self._pressed(msg, g('button_back')):
            self.abort()
        elif self.mode == MANUAL and lb:
            # bucket presets
            if self._pressed(msg, g('button_a')):
                self.lift, self.tilt = float(g('travel_lift')), float(g('travel_tilt'))
                self._log_mode('bucket: travel pose')
            elif self._pressed(msg, g('button_x')):
                self.lift, self.tilt = float(g('dig_pose_lift')), float(g('dig_pose_tilt'))
                self._log_mode('bucket: dig pose')
            elif self._pressed(msg, g('button_y')):
                self.lift, self.tilt = float(g('dump_lift')), float(g('dump_tilt'))
                self._log_mode('bucket: dump pose')
        elif self.mode == MANUAL:
            want = None
            if self._pressed(msg, g('button_y')):
                want = AUTO_DIG
            elif self._pressed(msg, g('button_x')):
                want = AUTO_DUMP
            elif self._pressed(msg, g('button_a')):
                want = AUTONOMY
            if want is not None:
                if not self._sticks_idle():
                    self._log_mode('%s ignored: release RB and centre the sticks first' % want, warn=True)
                elif want == AUTONOMY:
                    self.start_autonomy()
                else:
                    self.start_sequence(want)

        # speed scale on D-pad edge (not while LB = bucket mode)
        dy = self._axis(g('axis_dpad_y'))
        if not lb:
            if dy > 0.5 and self.dpad_prev <= 0.5:
                self.scale = min(1.0, self.scale + float(g('speed_scale_step')))
                self._log_mode('speed scale %.0f%%' % (self.scale * 100))
            elif dy < -0.5 and self.dpad_prev >= -0.5:
                self.scale = max(float(g('min_speed_scale')), self.scale - float(g('speed_scale_step')))
                self._log_mode('speed scale %.0f%%' % (self.scale * 100))
        self.dpad_prev = dy
        self.prev_buttons = list(msg.buttons)

    def _print_changes(self, msg):
        if len(self.prev_axes) != len(msg.axes):
            self.prev_axes = [0.0] * len(msg.axes)
        for i, b in enumerate(msg.buttons):
            pb = self.prev_buttons[i] if i < len(self.prev_buttons) else 0
            if b != pb:
                print('button[%d] -> %d' % (i, b), flush=True)
        for i, (a, pa) in enumerate(zip(msg.axes, self.prev_axes)):
            if abs(a - pa) > 0.3:
                print('axis[%d] -> %+.2f' % (i, a), flush=True)
        self.prev_axes = list(msg.axes)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (time.monotonic(), (p.position.x, p.position.y), yaw_of(p.orientation))

    def on_bucket(self, msg):
        try:
            self.bucket_state = json.loads(msg.data)
            self.bucket_reached = bool(self.bucket_state.get('reached', True))
        except ValueError:
            pass

    def on_auto_cmd(self, msg):
        self.auto_cmd, self.auto_cmd_t = msg, time.monotonic()

    def on_auto_lift(self, msg):
        self.auto_lift = msg.data

    def on_auto_tilt(self, msg):
        self.auto_tilt = msg.data

    def on_mission_state(self, msg):
        try:
            self.mission_state = json.loads(msg.data)
        except ValueError:
            return
        if (self.mode == AUTONOMY and time.monotonic() - self.auto_start_t > 2.0
                and self.mission_state.get('state') in ('DONE', 'STOPPED')):
            self._log_mode('mission %s - back to MANUAL' % self.mission_state.get('state'))
            self.mode = MANUAL

    # ------------------------------------------------------------------ manual drive
    def _manual(self):
        """(linear, angular, label) - robot_joystick_teleop.py logic."""
        g = self.g
        dz, expo = float(g('stick_deadzone')), clamp(float(g('expo')), 0.0, 1.0)
        drive = shape(self._axis(g('axis_drive')), dz, expo)
        steer = shape(self._axis(g('axis_steer')), dz, expo)
        lin = drive * float(g('max_linear')) * self.scale
        if abs(lin) < float(g('min_drive_speed')):
            lin = 0.0
        if lin == 0.0:
            if g('allow_spin') and steer != 0.0:
                return 0.0, steer * float(g('spin_max_angular')) * self.scale, 'SPIN'
            return 0.0, 0.0, 'IDLE'
        yaw_max = min(float(g('max_angular')), abs(lin) / float(g('min_turn_radius')))
        if lin < 0 and g('invert_steer_in_reverse'):
            steer = -steer
        return lin, steer * yaw_max, 'DRIVE'

    def _manual_bucket(self, dt):
        g = self.g
        if not self._btn(g('button_lb')):
            return
        dy, dx = self._axis(g('axis_dpad_y')), self._axis(g('axis_dpad_x'))
        if abs(dy) > 0.5:
            self.lift = clamp(self.lift + math.copysign(float(g('lift_rate')) * dt, dy),
                              float(g('lift_min')), float(g('lift_max')))
        if abs(dx) > 0.5:  # D-pad right (-1) tips the lip down, left (+1) raises it
            self.tilt = clamp(self.tilt + math.copysign(float(g('tilt_rate')) * dt, dx),
                              float(g('tilt_min')), float(g('tilt_max')))

    # ------------------------------------------------------------------ main loop
    def tick(self):
        now = time.monotonic()
        dt = clamp(now - self.last_tick, 0.0, 0.2)
        self.last_tick = now
        g = self.g
        t = Twist()
        label = self.mode
        joy_ok = self.joy is not None and now - self.joy_t <= float(g('joy_timeout'))

        if self.mode == ESTOP:
            label = 'E-STOP'
        elif self.mode == MANUAL:
            if not joy_ok:
                label = 'NO JOY SIGNAL' if self.joy is not None else 'WAITING FOR JOY'
            else:
                self._manual_bucket(dt)
                if self._btn(g('button_rb')):
                    t.linear.x, t.angular.z, label = self._manual()
                else:
                    label = 'DEADMAN RELEASED'
        elif self.mode in (AUTO_DIG, AUTO_DUMP):
            if self.odom is None or now - self.odom[0] > 0.5:
                label = 'WAITING FOR ODOM'      # hold still, keep the sequence where it is
            else:
                v, w, self.lift, self.tilt, done = self.runner.update(
                    now, self.odom[1], self.odom[2], self.bucket_reached)
                t.linear.x, t.angular.z = v, w
                label = self.runner.status
                if done:
                    self._log_mode('%s complete - announce "going to remote control", then drive (MANUAL)'
                                   % self.runner.label)
                    self.mode, self.runner = MANUAL, None
        elif self.mode == AUTONOMY:
            if now - self.auto_cmd_t <= float(g('auto_cmd_timeout')):
                t = self.auto_cmd
            else:
                label = 'AUTONOMY: waiting for mission commands'
            if self.auto_lift is not None:
                self.lift = self.auto_lift
            if self.auto_tilt is not None:
                self.tilt = self.auto_tilt
            if self.mission_state.get('status'):
                label = 'AUTONOMY: %s' % self.mission_state.get('status')

        self.cmd_pub.publish(t)
        self.lift_pub.publish(Float64(data=float(self.lift)))
        self.tilt_pub.publish(Float64(data=float(self.tilt)))
        self.mode_pub.publish(String(data=json.dumps({
            'mode': self.mode, 'label': label, 'estop': self.estop, 'speed_scale': self.scale,
            'joy_ok': joy_ok, 'step': self.runner.step_name if self.runner else None,
            'lift': self.lift, 'tilt': self.tilt, 'v': t.linear.x, 'w': t.angular.z,
            'mission': self.mission_state.get('state'), 'message': self.message})))

    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
