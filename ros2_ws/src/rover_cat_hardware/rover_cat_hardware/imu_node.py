#!/usr/bin/env python3
# Copied unchanged from det.txt.
"""
RealSense IMU -> rover IMU node (REP-103: x forward, y left, z up).

Pipeline: axis rotation -> gyro bias calibration -> median filter ->
low-pass filter -> Madgwick (6-DOF) orientation.

Publishes:  /imu/data_raw  (aligned + filtered, no orientation)
            /imu/data      (same + orientation)
            static TF      camera_imu_optical_frame -> imu_link  (optional)
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster

G = 9.80665


def quat_mult(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw])


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy])


class ImuRoverNode(Node):
    def __init__(self):
        super().__init__('imu_rover_node')

        self.declare_parameter('input_topic', '/camera/camera/imu')
        self.declare_parameter('raw_topic', '/imu/data_raw')
        self.declare_parameter('data_topic', '/imu/data')
        self.declare_parameter('output_frame', 'imu_link')
        # v_out = R @ v_in  (optical x right, y down, z fwd -> x fwd, y left, z up)
        self.declare_parameter('rotation', [0.0, 0.0, 1.0,
                                            -1.0, 0.0, 0.0,
                                            0.0, -1.0, 0.0])
        self.declare_parameter('accel_cutoff_hz', 20.0)
        self.declare_parameter('gyro_cutoff_hz', 30.0)
        self.declare_parameter('median_window', 3)
        self.declare_parameter('calibrate_gyro', True)
        self.declare_parameter('calibration_time', 4.0)
        self.declare_parameter('calibration_max_std', 0.02)
        self.declare_parameter('gyro_deadband', 0.0)
        # Madgwick
        self.declare_parameter('madgwick_beta', 0.05)
        self.declare_parameter('accel_reject_threshold', 2.0)  # m/s^2 away from g
        # TF
        self.declare_parameter('publish_static_tf', True)
        self.declare_parameter('tf_parent_frame', 'camera_imu_optical_frame')

        p = self.get_parameter
        self.R = np.array(p('rotation').value, dtype=float).reshape(3, 3)
        if abs(np.linalg.det(self.R) - 1.0) > 1e-6:
            self.get_logger().error('rotation is not a proper rotation (det != 1)')

        self.frame = p('output_frame').value
        self.fc_a = p('accel_cutoff_hz').value
        self.fc_g = p('gyro_cutoff_hz').value
        w = max(1, int(p('median_window').value))
        self.med_a = deque(maxlen=w)
        self.med_g = deque(maxlen=w)
        self.do_cal = p('calibrate_gyro').value
        self.cal_time = p('calibration_time').value
        self.cal_max_std = p('calibration_max_std').value
        self.deadband = p('gyro_deadband').value
        self.beta = p('madgwick_beta').value
        self.acc_thresh = p('accel_reject_threshold').value

        self.gyro_bias = np.zeros(3)
        self.cal_gyr = []
        self.cal_acc = []
        self.cal_start = None
        self.calibrated = not self.do_cal

        self.acc_f = None
        self.gyr_f = None
        self.last_t = None
        self.q = np.array([1.0, 0.0, 0.0, 0.0])   # w, x, y, z
        self.q_init = not self.do_cal and False    # set after calibration

        self.pub_raw = self.create_publisher(Imu, p('raw_topic').value, 50)
        self.pub_data = self.create_publisher(Imu, p('data_topic').value, 50)
        self.sub = self.create_subscription(
            Imu, p('input_topic').value, self.cb, qos_profile_sensor_data)

        if p('publish_static_tf').value:
            self.tf_bc = StaticTransformBroadcaster(self)
            self.publish_static_tf(p('tf_parent_frame').value)

        if self.do_cal:
            self.get_logger().info(
                f'Calibrating gyro for {self.cal_time}s - keep the rover STILL.')

    # ---------- helpers ----------
    def publish_static_tf(self, parent):
        # imu_link axes expressed in the parent frame = R^T
        M = self.R.T
        tr = np.trace(M)
        if tr > 0:
            s = math.sqrt(tr + 1.0) * 2
            qw, qx = 0.25 * s, (M[2, 1] - M[1, 2]) / s
            qy, qz = (M[0, 2] - M[2, 0]) / s, (M[1, 0] - M[0, 1]) / s
        elif M[0, 0] > M[1, 1] and M[0, 0] > M[2, 2]:
            s = math.sqrt(1.0 + M[0, 0] - M[1, 1] - M[2, 2]) * 2
            qw, qx = (M[2, 1] - M[1, 2]) / s, 0.25 * s
            qy, qz = (M[0, 1] + M[1, 0]) / s, (M[0, 2] + M[2, 0]) / s
        elif M[1, 1] > M[2, 2]:
            s = math.sqrt(1.0 + M[1, 1] - M[0, 0] - M[2, 2]) * 2
            qw, qx = (M[0, 2] - M[2, 0]) / s, (M[0, 1] + M[1, 0]) / s
            qy, qz = 0.25 * s, (M[1, 2] + M[2, 1]) / s
        else:
            s = math.sqrt(1.0 + M[2, 2] - M[0, 0] - M[1, 1]) * 2
            qw, qx = (M[1, 0] - M[0, 1]) / s, (M[0, 2] + M[2, 0]) / s
            qy, qz = (M[1, 2] + M[2, 1]) / s, 0.25 * s
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = self.frame
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf_bc.sendTransform(t)

    @staticmethod
    def alpha(dt, fc):
        if fc <= 0.0:
            return 1.0
        rc = 1.0 / (2.0 * math.pi * fc)
        return dt / (dt + rc)

    def rot_cov(self, cov):
        c = np.array(cov, dtype=float).reshape(3, 3)
        return (self.R @ c @ self.R.T).flatten().tolist()

    def madgwick(self, acc, gyr, dt):
        q = self.q
        qw, qx, qy, qz = q
        # gyro integration term
        qdot = 0.5 * quat_mult(q, np.array([0.0, *gyr]))

        n = np.linalg.norm(acc)
        # only correct with accel when it is close to 1 g (rover not accelerating hard)
        if n > 1e-6 and abs(n - G) < self.acc_thresh and self.beta > 0.0:
            a = acc / n
            f = np.array([
                2 * (qx * qz - qw * qy) - a[0],
                2 * (qw * qx + qy * qz) - a[1],
                2 * (0.5 - qx * qx - qy * qy) - a[2]])
            J = np.array([
                [-2 * qy, 2 * qz, -2 * qw, 2 * qx],
                [2 * qx, 2 * qw, 2 * qz, 2 * qy],
                [0.0, -4 * qx, -4 * qy, 0.0]])
            grad = J.T @ f
            gn = np.linalg.norm(grad)
            if gn > 0:
                qdot -= self.beta * grad / gn

        self.q = q + qdot * dt
        self.q /= np.linalg.norm(self.q)

    # ---------- main callback ----------
    def cb(self, msg: Imu):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        acc = self.R @ np.array([msg.linear_acceleration.x,
                                 msg.linear_acceleration.y,
                                 msg.linear_acceleration.z])
        gyr = self.R @ np.array([msg.angular_velocity.x,
                                 msg.angular_velocity.y,
                                 msg.angular_velocity.z])

        # ---- calibration (also gives the initial roll/pitch) ----
        if not self.calibrated:
            if self.cal_start is None:
                self.cal_start = t
            self.cal_gyr.append(gyr.copy())
            self.cal_acc.append(acc.copy())
            if t - self.cal_start >= self.cal_time:
                g = np.array(self.cal_gyr)
                std = g.std(axis=0)
                if np.any(std > self.cal_max_std):
                    self.get_logger().warn(
                        f'Motion during calibration (std={std}). Restarting...')
                    self.cal_gyr.clear()
                    self.cal_acc.clear()
                    self.cal_start = None
                else:
                    self.gyro_bias = g.mean(axis=0)
                    a = np.array(self.cal_acc).mean(axis=0)
                    roll = math.atan2(a[1], a[2])
                    pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
                    self.q = quat_from_rpy(roll, pitch, 0.0)
                    self.calibrated = True
                    self.get_logger().info(
                        f'Gyro bias (rad/s): {self.gyro_bias}. '
                        f'Initial roll={math.degrees(roll):.1f} '
                        f'pitch={math.degrees(pitch):.1f} deg. Publishing.')
            return

        gyr = gyr - self.gyro_bias

        # ---- median filter ----
        self.med_a.append(acc)
        self.med_g.append(gyr)
        acc = np.median(np.array(self.med_a), axis=0)
        gyr = np.median(np.array(self.med_g), axis=0)

        # ---- low-pass filter ----
        dt = 0.005
        if self.last_t is None or self.acc_f is None:
            self.acc_f, self.gyr_f = acc, gyr
        else:
            dt = t - self.last_t
            if dt <= 0.0 or dt > 0.5:
                dt = 0.005
            self.acc_f += self.alpha(dt, self.fc_a) * (acc - self.acc_f)
            self.gyr_f += self.alpha(dt, self.fc_g) * (gyr - self.gyr_f)
        self.last_t = t

        gyr_out = self.gyr_f.copy()
        if self.deadband > 0.0:
            gyr_out[np.abs(gyr_out) < self.deadband] = 0.0

        # ---- orientation ----
        self.madgwick(self.acc_f, gyr_out, dt)

        # ---- publish ----
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        (out.linear_acceleration.x, out.linear_acceleration.y,
         out.linear_acceleration.z) = map(float, self.acc_f)
        (out.angular_velocity.x, out.angular_velocity.y,
         out.angular_velocity.z) = map(float, gyr_out)
        out.linear_acceleration_covariance = self.rot_cov(msg.linear_acceleration_covariance)
        out.angular_velocity_covariance = self.rot_cov(msg.angular_velocity_covariance)

        raw = out
        raw.orientation_covariance[0] = -1.0
        self.pub_raw.publish(raw)

        full = Imu()
        full.header = raw.header
        full.linear_acceleration = raw.linear_acceleration
        full.angular_velocity = raw.angular_velocity
        full.linear_acceleration_covariance = raw.linear_acceleration_covariance
        full.angular_velocity_covariance = raw.angular_velocity_covariance
        full.orientation.w, full.orientation.x = float(self.q[0]), float(self.q[1])
        full.orientation.y, full.orientation.z = float(self.q[2]), float(self.q[3])
        full.orientation_covariance = [0.01, 0.0, 0.0,
                                       0.0, 0.01, 0.0,
                                       0.0, 0.0, 0.1]   # yaw drifts, less trusted
        self.pub_data.publish(full)


def main():
    rclpy.init()
    node = ImuRoverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
