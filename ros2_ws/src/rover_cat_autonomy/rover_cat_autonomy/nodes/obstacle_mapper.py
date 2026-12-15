#!/usr/bin/env python3
"""obstacle_mapper - builds the virtual map from the depth camera.

subscribes  /camera/depth/image_raw   (sensor_msgs/Image, 32FC1 metres)
            /camera/depth/camera_info (optional intrinsics)
            /robot_pose               (pose in the arena map, from aruco_localizer)
            /localization/status
publishes   /virtual_map              (nav_msgs/OccupancyGrid, frame map)
service     /virtual_map/clear        (std_srvs/Trigger)

Only what the camera sees goes into the map: boulders above the ground plane,
craters below it.  Nothing is pre-loaded, and returns from the walls are
dropped (rules: no uploaded obstacle locations, walls not used for sensing).
"""
import bisect
import json
from collections import deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rover_cat_autonomy.core.arena import ArenaConfig
from rover_cat_autonomy.core.costmap import GridSpec, OccupancyGrid
from rover_cat_autonomy.core.depth_mapper import DepthObstacleMapper
from rover_cat_autonomy.core.geometry import wrap_angle
from rover_cat_autonomy.nodes.ros_utils import (camera_info_plausible, default_arena_config, image_to_numpy,
                                                quat_to_yaw, stamp_to_sec)

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ObstacleMapperNode(Node):
    def __init__(self):
        super().__init__('obstacle_mapper')
        p = self.declare_parameter
        p('arena_config', default_arena_config())
        p('depth_topic', '/camera/depth/image_raw')
        p('depth_info_topic', '/camera/depth/camera_info')
        p('resolution', 0.05)
        p('stride', 4)
        p('max_range', 2.8)
        p('h_obstacle', 0.08)
        p('h_crater', -0.06)
        p('max_rate', 5.0)
        p('max_sigma_xy', 0.30)
        p('max_turn_rate', 0.7)        # rad/s - skip frames while spinning fast
        p('publish_rate', 2.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.cfg = ArenaConfig.load(g('arena_config'))
        self.spec = GridSpec.from_arena(self.cfg.arena, g('resolution'))
        self.grid = OccupancyGrid(self.spec, self.cfg.arena)
        self.mapper = DepthObstacleMapper(self.cfg, stride=g('stride'), max_range=g('max_range'),
                                          h_obstacle=g('h_obstacle'), h_crater=g('h_crater'))
        self.min_dt = 1.0 / g('max_rate')
        self.max_sigma = g('max_sigma_xy')
        self.max_turn = g('max_turn_rate')
        self.poses_t = deque(maxlen=200)
        self.poses = deque(maxlen=200)
        self.status = {}
        self.last_t = -1e9
        self.got_info = False
        self.frames = 0

        self.create_subscription(Image, g('depth_topic'), self.on_depth, SENSOR_QOS)
        self.create_subscription(CameraInfo, g('depth_info_topic'), self.on_info, SENSOR_QOS)
        self.create_subscription(PoseWithCovarianceStamped, '/robot_pose', self.on_pose, 50)
        self.create_subscription(String, '/localization/status', self.on_status, 10)
        self.map_pub = self.create_publisher(OccupancyGridMsg, '/virtual_map', MAP_QOS)
        self.create_service(Trigger, '/virtual_map/clear', self.on_clear)
        self.create_timer(1.0 / g('publish_rate'), self.publish_map)
        self.create_timer(10.0, self.report)
        self.get_logger().info('obstacle_mapper: %dx%d grid @ %.2f m' % (self.spec.width, self.spec.height,
                                                                         self.spec.res))

    def on_info(self, msg):
        if msg.k[0] > 0 and not self.got_info:
            self.got_info = True
            ok, why = camera_info_plausible(msg.k, msg.width, msg.height, self.mapper.cam)
            if not ok:
                # Ignition Fortress depth-camera camera_info carries default intrinsics: keep arena.yaml's
                self.get_logger().warn('ignoring depth camera_info (%s) - using arena.yaml camera.depth: '
                                       'fx %.1f cx %.1f cy %.1f' % (why, self.mapper.cam.fx, self.mapper.cam.cx,
                                                                    self.mapper.cam.cy))
                return
            self.mapper.cam.update_from_K(msg.k, msg.width, msg.height)
            self.mapper._shape = None
            self.get_logger().info('depth intrinsics from camera_info: fx %.1f cx %.1f cy %.1f' % (
                msg.k[0], msg.k[2], msg.k[5]))

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            pass

    def on_pose(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        p = msg.pose.pose
        if self.poses_t and t <= self.poses_t[-1]:
            return
        self.poses_t.append(t)
        self.poses.append((p.position.x, p.position.y, quat_to_yaw(p.orientation)))

    def pose_at(self, t):
        ts = list(self.poses_t)
        if not ts or t < ts[0] - 0.05 or t > ts[-1] + 0.15:
            return None, None
        k = min(max(bisect.bisect_left(ts, t), 1), len(ts) - 1)
        t0, t1 = ts[k - 1], ts[k]
        p0, p1 = self.poses[k - 1], self.poses[k]
        a = min(max((t - t0) / max(t1 - t0, 1e-6), 0.0), 1.0)
        pose = (p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]),
                wrap_angle(p0[2] + a * wrap_angle(p1[2] - p0[2])))
        rate = abs(wrap_angle(p1[2] - p0[2])) / max(t1 - t0, 1e-3)
        return pose, rate

    def on_depth(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if t - self.last_t < self.min_dt:
            return
        if not self.status.get('localized') or self.status.get('sigma_xy', 99) > self.max_sigma:
            return
        pose, rate = self.pose_at(t)
        if pose is None or rate > self.max_turn:
            return
        try:
            depth = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self.last_t = t
        hit, free = self.mapper.process(depth, pose)
        self.grid.integrate(hit, free)
        self.frames += 1

    def on_clear(self, req, res):
        self.grid = OccupancyGrid(self.spec, self.cfg.arena)
        res.success = True
        res.message = 'virtual map cleared'
        return res

    def publish_map(self):
        m = OccupancyGridMsg()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.info.resolution = float(self.spec.res)
        m.info.width, m.info.height = self.spec.width, self.spec.height
        m.info.origin.position.x = float(self.spec.origin_x)
        m.info.origin.position.y = float(self.spec.origin_y)
        m.info.origin.orientation.w = 1.0
        m.data = self.grid.to_int8().ravel().tolist()
        self.map_pub.publish(m)

    def report(self):
        st = self.mapper.last_stats
        self.get_logger().info('depth frames used %d, obstacle cells %d, last frame: %s' % (
            self.frames, int(self.grid.occupied().sum()), {k: (round(v, 3) if isinstance(v, float) else v)
                                                           for k, v in st.items()}))


def main():
    rclpy.init()
    node = ObstacleMapperNode()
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
