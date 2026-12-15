#!/usr/bin/env python3
# Copied unchanged from det.txt.
"""
Rover odometry: 4-wheel encoder distance + IMU (gyro/accel) -> /odom + TF.

Why fuse?  On a skid-steer rover on sand, wheel-based yaw is poor (the wheels slip
sideways when turning), but wheel *distance* is good.  The IMU gyro is good for
yaw/tilt but cannot give distance.  So:

    distance  <- wheel encoders   (signed forward distance from robot_drive_node)
    yaw       <- gyro z (tilt-corrected), with zero-velocity bias update
    roll/pitch<- complementary filter (gyro + accelerometer)
    x, y, z   <- dead reckoning: distance projected with yaw (and pitch)

Inputs
    wheel_odom (nav_msgs/Odometry)  from robot_drive_node  (pose.position.x = signed distance)
    /imu/data_raw (sensor_msgs/Imu) from the IMU node       (REP-103 aligned, gyro bias removed)

Outputs
    /odom  (nav_msgs/Odometry)   fused odometry, frame odom -> base_link
    TF     odom -> base_link     (optional)
Service
    /reset_fused_odom (std_srvs/Empty)   zero the pose

Run (drive node remapped so the fused result owns /odom):
    ros2 run <pkg> robot_drive_node  --ros-args -r odom:=wheel_odom -p track_width:=0.40
    python3 imu_rover_node.py
    python3 rover_odom_node.py

or without a package:
    python3 robot_drive_node.py --ros-args -r odom:=wheel_odom -p track_width:=0.40

Assumes imu_link is at the same orientation as base_link (the IMU node already rotates
the data into x-forward / y-left / z-up).  Only orientation matters, not position.
"""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

G = 9.80665


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    # returns x, y, z, w
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RoverOdomNode(Node):
    def __init__(self):
        super().__init__('rover_odom_node')

        self.declare_parameter('wheel_odom_topic', 'wheel_odom')
        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('use_tilt_compensation', True)   # project distance with pitch, z from slope
        self.declare_parameter('tilt_time_const', 1.0)          # s, accel correction of roll/pitch
        self.declare_parameter('accel_reject_threshold', 2.0)   # m/s^2 away from g -> ignore accel
        self.declare_parameter('imu_timeout', 0.3)              # s, fall back to wheel yaw rate
        self.declare_parameter('max_step', 0.5)                 # m, bigger jump = wheel odom was reset
        # stationary detection (from wheel odom)
        self.declare_parameter('still_lin', 0.01)               # m/s
        self.declare_parameter('still_ang', 0.02)               # rad/s
        self.declare_parameter('bias_gain', 0.005)              # residual gyro bias learning rate
        self.declare_parameter('yaw_deadband', 0.003)           # rad/s, frozen when stationary
        # covariances
        self.declare_parameter('var_xy', 0.01)
        self.declare_parameter('var_z', 0.05)
        self.declare_parameter('var_rp', 0.01)
        self.declare_parameter('var_yaw', 0.05)

        p = lambda n: self.get_parameter(n).value
        self.odom_frame = p('odom_frame')
        self.base_frame = p('base_frame')
        self.use_tilt = bool(p('use_tilt_compensation'))
        self.tau = float(p('tilt_time_const'))
        self.acc_thresh = float(p('accel_reject_threshold'))
        self.imu_timeout = float(p('imu_timeout'))
        self.max_step = float(p('max_step'))
        self.still_lin = float(p('still_lin'))
        self.still_ang = float(p('still_ang'))
        self.bias_gain = float(p('bias_gain'))
        self.yaw_db = float(p('yaw_deadband'))
        self.var_xy, self.var_z = float(p('var_xy')), float(p('var_z'))
        self.var_rp, self.var_yaw = float(p('var_rp')), float(p('var_yaw'))

        # pose state
        self.x = self.y = self.z = 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.yaw_rate = 0.0
        self.yaw_prev = 0.0

        # IMU state
        self.att_init = False
        self.last_imu_t = None
        self.last_imu_mono = 0.0
        self.gyro_bias = np.zeros(3)     # residual bias on top of the IMU node's calibration

        # wheel state
        self.prev_wheel_x = None
        self.last_wheel_mono = None
        self.stationary = True
        self.wheel_wz = 0.0

        self.pub = self.create_publisher(Odometry, p('odom_topic'), 10)
        self.tf_bc = TransformBroadcaster(self) if p('publish_tf') else None
        self.create_subscription(Imu, p('imu_topic'), self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('wheel_odom_topic'), self._on_wheel, 10)
        self.create_service(Empty, 'reset_fused_odom', self._on_reset)

        self.get_logger().info(
            f"Fusing '{p('wheel_odom_topic')}' + '{p('imu_topic')}' -> '{p('odom_topic')}'")

    # ------------------------------------------------------------ IMU
    def _on_imu(self, msg: Imu):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        acc = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                        msg.linear_acceleration.z])
        gyr = np.array([msg.angular_velocity.x, msg.angular_velocity.y,
                        msg.angular_velocity.z])
        self.last_imu_mono = time.monotonic()

        acc_ok = abs(np.linalg.norm(acc) - G) < self.acc_thresh
        roll_a = math.atan2(acc[1], acc[2])
        pitch_a = math.atan2(-acc[0], math.hypot(acc[1], acc[2]))

        if not self.att_init:
            self.roll, self.pitch = roll_a, pitch_a   # rover assumed level-ish & still at start
            self.att_init = True
            self.last_imu_t = t
            return

        dt = t - self.last_imu_t
        self.last_imu_t = t
        if dt <= 0.0 or dt > 0.5:
            return

        # learn leftover gyro bias while the wheels say we are not moving
        if self.stationary and np.linalg.norm(gyr - self.gyro_bias) < 0.05:
            self.gyro_bias += self.bias_gain * (gyr - self.gyro_bias)
        gx, gy, gz = gyr - self.gyro_bias

        r, p_ = self.roll, self.pitch
        cp = max(math.cos(p_), 0.1)                   # avoid singularity at +-90 deg
        tp = math.sin(p_) / cp
        roll_dot = gx + math.sin(r) * tp * gy + math.cos(r) * tp * gz
        pitch_dot = math.cos(r) * gy - math.sin(r) * gz
        yaw_dot = (math.sin(r) * gy + math.cos(r) * gz) / cp

        self.roll += roll_dot * dt
        self.pitch += pitch_dot * dt

        if acc_ok:
            k = dt / (self.tau + dt)
            self.roll += k * wrap(roll_a - self.roll)
            self.pitch += k * wrap(pitch_a - self.pitch)

        if self.stationary and abs(yaw_dot) < self.yaw_db:
            yaw_dot = 0.0                              # zero-velocity: hold heading
        self.yaw += yaw_dot * dt
        self.yaw_rate = yaw_dot

    # ------------------------------------------------------------ wheels
    def _on_wheel(self, msg: Odometry):
        now = time.monotonic()
        wx = msg.pose.pose.position.x
        v = msg.twist.twist.linear.x
        wz = msg.twist.twist.angular.z
        self.wheel_wz = wz
        self.stationary = abs(v) < self.still_lin and abs(wz) < self.still_ang

        if self.prev_wheel_x is None or self.last_wheel_mono is None:
            self.prev_wheel_x = wx
            self.last_wheel_mono = now
            self.yaw_prev = self.yaw
            return

        dt = max(now - self.last_wheel_mono, 1e-3)
        self.last_wheel_mono = now
        d = wx - self.prev_wheel_x
        self.prev_wheel_x = wx
        if abs(d) > self.max_step:
            self.get_logger().warn(f'Wheel odom jumped {d:.2f} m (reset?) - ignoring this step')
            d = 0.0

        imu_ok = self.att_init and (now - self.last_imu_mono) < self.imu_timeout
        if not imu_ok:
            self.get_logger().warn('IMU stale - using wheel yaw rate (less accurate)',
                                   throttle_duration_sec=2.0)
            self.yaw += wz * dt
            self.yaw_rate = wz

        yaw_mid = 0.5 * (self.yaw_prev + self.yaw)    # heading over this step
        self.yaw_prev = self.yaw

        if self.use_tilt and imu_ok:
            d_h = d * math.cos(self.pitch)
            self.z += -d * math.sin(self.pitch)       # ROS: nose up = negative pitch
        else:
            d_h = d
        self.x += d_h * math.cos(yaw_mid)
        self.y += d_h * math.sin(yaw_mid)

        self._publish(msg, v, imu_ok)

    # ------------------------------------------------------------ output
    def _publish(self, wheel_msg: Odometry, v, imu_ok):
        qx, qy, qz, qw = quat_from_rpy(self.roll, self.pitch, wrap(self.yaw))
        stamp = wheel_msg.header.stamp

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.position.z = self.z
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = qx, qy
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x = v
        od.twist.twist.angular.z = self.yaw_rate if imu_ok else self.wheel_wz

        pc = [0.0] * 36
        for i, var in enumerate([self.var_xy, self.var_xy, self.var_z,
                                 self.var_rp, self.var_rp, self.var_yaw]):
            pc[i * 7] = var
        od.pose.covariance = pc
        tc = [0.0] * 36
        for i, var in enumerate([0.005, 0.01, 0.01, 0.01, 0.01, 0.01]):
            tc[i * 7] = var
        od.twist.covariance = tc
        self.pub.publish(od)

        if self.tf_bc:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = self.z
            t.transform.rotation.x, t.transform.rotation.y = qx, qy
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf_bc.sendTransform(t)

    def _on_reset(self, request, response):
        self.x = self.y = self.z = 0.0
        self.yaw = self.yaw_prev = 0.0
        self.get_logger().info('Fused odometry reset.')
        return response


def main():
    rclpy.init()
    node = RoverOdomNode()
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
