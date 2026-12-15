#!/usr/bin/env python3
"""aruco_localizer - where is the robot in the arena?

subscribes  /camera/color/image_raw  (sensor_msgs/Image)       marker detection
            /camera/color/camera_info (sensor_msgs/CameraInfo)  intrinsics (optional)
            /odom                    (nav_msgs/Odometry)        wheel odometry
            /imu                     (sensor_msgs/Imu)          gyro yaw rate (optional)
publishes   /robot_pose              (geometry_msgs/PoseWithCovarianceStamped, frame map)
            /localization/status     (std_msgs/String, JSON)    everything the mission needs
            /aruco/fix               (PoseWithCovarianceStamped) raw marker fixes (debug)
            /aruco/debug_image       (sensor_msgs/Image)        detections drawn (debug)
            TF map -> odom (and odom -> base_link from /odom if publish_odom_tf)
"""
import json
import math
import statistics

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from rover_cat_autonomy.core.arena import ArenaConfig
from rover_cat_autonomy.core.aruco_solver import ArucoDetector, GroundPoseSolver
from rover_cat_autonomy.core.geometry import se2_compose, se2_inverse
from rover_cat_autonomy.core.localizer import Localizer, PoseEKF
from rover_cat_autonomy.nodes.ros_utils import (camera_info_plausible, default_arena_config, image_to_numpy,
                                                numpy_to_image, quat_to_yaw, stamp_to_sec, yaw_to_quat)

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)


class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_localizer')
        p = self.declare_parameter
        p('arena_config', default_arena_config())
        p('color_topic', '/camera/color/image_raw')
        p('camera_info_topic', '/camera/color/camera_info')
        p('odom_topic', '/odom')
        p('imu_topic', '/imu')
        p('use_imu', True)
        p('map_frame', 'map')
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('publish_tf', True)
        p('publish_odom_tf', True)
        p('publish_debug_image', True)
        p('max_rms_px', 2.5)
        p('base_height', -1.0)          # <0: take it from arena.yaml
        p('status_rate', 20.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.cfg = ArenaConfig.load(g('arena_config'))
        if g('base_height') > 0:
            self.cfg.robot.base_height = g('base_height')
        self.detector = ArucoDetector(self.cfg.dictionary)
        self.solver = GroundPoseSolver(self.cfg, max_rms_px=g('max_rms_px'))
        # dead reckoning pivots about the skid-steer rotation centre (arena.yaml robot.rotation_center_x)
        self.loc = Localizer(PoseEKF(), rotation_center_x=self.cfg.robot.rotation_center_x,
                             rotation_center_y=self.cfg.robot.rotation_center_y)
        self.use_imu = g('use_imu')
        self.frames = (g('map_frame'), g('odom_frame'), g('base_frame'))
        self.pub_tf, self.pub_odom_tf = g('publish_tf'), g('publish_odom_tf')
        self.debug = g('publish_debug_image')

        self.last_odom = None           # (t, (x, y, yaw)) from the /odom message
        self.visible = []
        self.visible_t = None
        self.last_result = 'none'
        self.got_info = False
        self.height_samples = []
        self.imu_seen = False

        self.create_subscription(Image, g('color_topic'), self.on_image, SENSOR_QOS)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, SENSOR_QOS)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 100)
        if self.use_imu:
            # deep queue: every gyro sample is integrated, none may be dropped while an image is processed
            self.create_subscription(Imu, g('imu_topic'), self.on_imu,
                                     QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                                history=HistoryPolicy.KEEP_LAST, depth=100))
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/robot_pose', 10)
        self.fix_pub = self.create_publisher(PoseWithCovarianceStamped, '/aruco/fix', 10)
        self.status_pub = self.create_publisher(String, '/localization/status', 10)
        self.dbg_pub = self.create_publisher(Image, '/aruco/debug_image', 2)
        self.tfb = TransformBroadcaster(self)
        self.create_timer(1.0 / g('status_rate'), self.publish_state)
        self.create_timer(5.0, self.report)
        self.get_logger().info('aruco_localizer: %d markers (%s %.0f cm) from %s' % (
            len(self.cfg.markers), self.cfg.dictionary, self.cfg.marker_size * 100, g('arena_config')))

    # ── sensors ─────────────────────────────────────────────────────────
    def on_info(self, msg):
        if msg.k[0] > 0 and not self.got_info:
            ok, why = camera_info_plausible(msg.k, msg.width, msg.height, self.cfg.color_cam)
            if not ok:
                self.got_info = True
                self.get_logger().warn('ignoring colour camera_info (%s) - using arena.yaml camera.color' % why)
                return
            self.cfg.color_cam.update_from_K(msg.k, msg.width, msg.height)
            self.got_info = True
            self.get_logger().info('colour intrinsics from camera_info: fx %.1f cx %.1f cy %.1f (%dx%d)' % (
                msg.k[0], msg.k[2], msg.k[5], msg.width, msg.height))

    def on_imu(self, msg):
        self.imu_seen = True
        self.loc.on_gyro(stamp_to_sec(msg.header.stamp), msg.angular_velocity.z)

    def on_odom(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        self.loc.on_odom(t, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        p = msg.pose.pose
        self.last_odom = (t, (p.position.x, p.position.y, quat_to_yaw(p.orientation)), msg.header.stamp)

    def on_image(self, msg):
        try:
            rgb = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if not self.got_info and (rgb.shape[1] != self.cfg.color_cam.width or rgb.shape[0] != self.cfg.color_cam.height):
            self.get_logger().warn('image %dx%d differs from arena.yaml camera %dx%d and no camera_info yet' % (
                rgb.shape[1], rgb.shape[0], self.cfg.color_cam.width, self.cfg.color_cam.height),
                throttle_duration_sec=10.0)
        t = stamp_to_sec(msg.header.stamp)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        dets = self.detector.detect(gray)
        self.visible = [i for i, _ in dets]
        if dets:
            self.visible_t = t
        fix = self.solver.solve(dets, prior=self.loc.pose) if dets else None
        if fix is not None:
            self.last_result = self.loc.on_fix(t, fix.pose, fix.cov)
            if fix.base_height is not None and min(fix.distances) < 1.6 and len(self.height_samples) < 200:
                self.height_samples.append(fix.base_height)
            m = PoseWithCovarianceStamped()
            m.header.stamp = msg.header.stamp
            m.header.frame_id = self.frames[0]
            self._fill_pose(m, fix.pose, fix.cov)
            self.fix_pub.publish(m)
            if self.last_result in ('initialized', 'reset', 'relocked'):
                self.get_logger().info('localisation %s: (%.2f, %.2f, %.1f deg) from markers %s' % (
                    self.last_result, fix.pose[0], fix.pose[1], math.degrees(fix.pose[2]), fix.ids))
        elif dets:
            self.last_result = 'no-solution'
        if self.debug and self.dbg_pub.get_subscription_count() > 0:
            vis = rgb.copy()
            for i, c in dets:
                pts = c.astype(np.int32)
                cv2.polylines(vis, [pts], True, (0, 255, 0), 2)
                cv2.putText(vis, 'id%d' % i, tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            txt = 'fix rms %.2fpx' % fix.rms_px if fix else ('markers %s' % self.visible)
            cv2.putText(vis, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            self.dbg_pub.publish(numpy_to_image(vis, msg.header.stamp, msg.header.frame_id, Image))

    # ── outputs ─────────────────────────────────────────────────────────
    def _fill_pose(self, m, pose, cov):
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.position.z = 0.0
        q = yaw_to_quat(pose[2])
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        c = np.zeros((6, 6))
        if cov is not None:
            c[0, 0], c[0, 1], c[1, 0], c[1, 1] = cov[0, 0], cov[0, 1], cov[1, 0], cov[1, 1]
            c[0, 5], c[5, 0], c[1, 5], c[5, 1] = cov[0, 2], cov[2, 0], cov[1, 2], cov[2, 1]
            c[5, 5] = cov[2, 2]
        c[2, 2] = c[3, 3] = c[4, 4] = 1e-3
        m.pose.covariance = [float(v) for v in c.ravel()]

    def publish_state(self):
        if self.last_odom is None:
            return
        t, odom_pose, stamp = self.last_odom
        pose = self.loc.pose
        sxy, syaw = self.loc.ekf.sigmas()
        fix_t = self.loc.ekf.last_fix_t
        status = {
            'stamp': t,
            'initialized': self.loc.ekf.initialized,
            'localized': self.loc.is_localized(),
            'pose': list(pose) if pose else None,
            'sigma_xy': sxy if math.isfinite(sxy) else 99.0,
            'sigma_yaw_deg': math.degrees(syaw) if math.isfinite(syaw) else 999.0,
            'dr_pose': list(self.loc.dr.pose),
            'visible': self.visible if (self.visible_t is not None and t - self.visible_t < 0.5) else [],
            'last_fix_t': fix_t,
            'last_fix_age': (t - fix_t) if fix_t is not None else None,
            'last_result': self.last_result,
            'n_fixes': self.loc.ekf.n_fixes,
            'n_relocks': self.loc.n_relocks,
            'last_fix_sigma': list(self.loc.last_fix_sigma),
            'gyro_bias': self.loc.dr.gyro_bias,
            'imu': self.imu_seen,
        }
        self.status_pub.publish(String(data=json.dumps(status)))
        mf, of, bf = self.frames
        if self.pub_odom_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id, tf.child_frame_id = of, bf
            tf.transform.translation.x, tf.transform.translation.y = odom_pose[0], odom_pose[1]
            q = yaw_to_quat(odom_pose[2])
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = q
            self.tfb.sendTransform(tf)
        if pose is None:
            return
        m = PoseWithCovarianceStamped()
        m.header.stamp = stamp
        m.header.frame_id = mf
        self._fill_pose(m, pose, self.loc.cov)
        self.pose_pub.publish(m)
        if self.pub_tf:
            T_map_odom = se2_compose(pose, se2_inverse(odom_pose))
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id, tf.child_frame_id = mf, of
            tf.transform.translation.x, tf.transform.translation.y = T_map_odom[0], T_map_odom[1]
            q = yaw_to_quat(T_map_odom[2])
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = q
            self.tfb.sendTransform(tf)

    def report(self):
        pose = self.loc.pose
        sxy, syaw = self.loc.ekf.sigmas()
        if not self.imu_seen and self.use_imu:
            self.get_logger().warn('no /imu messages - yaw comes from wheel odometry (poor for skid steer). '
                                   'Use urdf/rover_cat.urdf from this package (adds an IMU) and bridge /imu.',
                                   throttle_duration_sec=30.0)
        if pose is None:
            self.get_logger().info('not localised yet - markers in view: %s' % (self.visible,))
        else:
            self.get_logger().info('pose (%.2f, %.2f, %.0f deg)  sigma %.3f m / %.1f deg  fixes %d  last: %s' % (
                pose[0], pose[1], math.degrees(pose[2]), sxy, math.degrees(syaw), self.loc.ekf.n_fixes,
                self.last_result))
        if len(self.height_samples) >= 15 and len(self.height_samples) % 15 == 0:
            med = statistics.median(self.height_samples)
            if abs(med - self.cfg.robot.base_height) > 0.015:
                self.get_logger().info('markers suggest base_link is %.3f m above the sand (arena.yaml says %.3f). '
                                       'Set robot.base_height if you want the exact value.' % (
                                           med, self.cfg.robot.base_height))


def main():
    rclpy.init()
    node = ArucoLocalizer()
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
