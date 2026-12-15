#!/usr/bin/env python3
"""map_viewer - the 2-D virtual map of the arena.

Draws the arena layout (zones, berm box, our markers), the obstacles the depth
camera has found, the inflated no-go area, the robot footprint with its pose
uncertainty, the planned path and the mission state.  Shows an OpenCV window
and also publishes the picture on /virtual_map/image (for rqt_image_view or a
headless machine).
"""
import json
import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rover_cat_autonomy.core.arena import ArenaConfig
from rover_cat_autonomy.core.costmap import CostMap, GridSpec
from rover_cat_autonomy.core.rendering import MapRenderer
from rover_cat_autonomy.nodes.ros_utils import default_arena_config, numpy_to_image

MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MapViewer(Node):
    def __init__(self):
        super().__init__('map_viewer')
        self.declare_parameter('arena_config', default_arena_config())
        self.declare_parameter('show_window', True)
        self.declare_parameter('rate', 5.0)
        self.declare_parameter('save_path', '')
        self.cfg = ArenaConfig.load(self.get_parameter('arena_config').value)
        self.show = self.get_parameter('show_window').value
        self.save_path = self.get_parameter('save_path').value
        self.r = MapRenderer(self.cfg)
        self.grid = None
        self.spec = None
        self.inflated = None
        self.loc = {}
        self.mstate = {}
        self.path = []
        self.trail = []
        self.create_subscription(OccupancyGridMsg, '/virtual_map', self.on_map, MAP_QOS)
        self.create_subscription(String, '/localization/status', self.on_loc, 10)
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.create_subscription(Path, '/mission/path', self.on_path, 2)
        self.img_pub = self.create_publisher(Image, '/virtual_map/image', 1)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.draw)
        self.n = 0

    def on_map(self, msg):
        self.spec = GridSpec(msg.info.origin.position.x, msg.info.origin.position.y, msg.info.resolution,
                             msg.info.width, msg.info.height)
        self.grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        xs, ys = self.spec.centers()
        a = self.cfg.arena
        outside = ~((xs > a.x_min) & (xs < a.x_max) & (ys > a.y_min) & (ys < a.y_max))
        cm = CostMap(self.spec).build(self.grid >= 50, outside)
        self.inflated = (cm.dist_obs < cm.obstacle_lethal) & (self.grid < 50)

    def on_loc(self, msg):
        try:
            self.loc = json.loads(msg.data)
        except ValueError:
            return
        p = self.loc.get('pose')
        if p and (not self.trail or math.hypot(p[0] - self.trail[-1][0], p[1] - self.trail[-1][1]) > 0.05):
            self.trail.append((p[0], p[1]))
            self.trail = self.trail[-3000:]

    def on_state(self, msg):
        try:
            self.mstate = json.loads(msg.data)
        except ValueError:
            pass

    def on_path(self, msg):
        self.path = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]

    def draw(self):
        img = self.r.base_image()
        if self.grid is not None:
            self.r.draw_grid(img, self.spec, self.grid, self.inflated)
        if len(self.trail) > 1:
            self.r.draw_path(img, self.trail, color=(255, 140, 40))
        self.r.draw_path(img, self.path)
        goal = self.mstate.get('goal')
        if goal:
            self.r.draw_goal(img, goal)
        L = self.loc
        pose = L.get('pose')
        vis = L.get('visible', [])
        self.r.draw_markers(img, highlight=vis)
        cov = None
        if pose:
            sxy = L.get('sigma_xy', 0.0)
            cov = np.diag([sxy ** 2, sxy ** 2, 0.0])
            self.r.draw_robot(img, pose, cov=cov, localized=L.get('localized', False))
            self.r.draw_sightlines(img, pose, vis)
        lines = [
            'MISSION: %s   cycle %d' % (self.mstate.get('state', '-'), self.mstate.get('cycle', 0)),
            (self.mstate.get('status', '') or '')[:60],
            'cmd v %.2f m/s  w %.2f rad/s' % (self.mstate.get('v', 0.0), self.mstate.get('w', 0.0)),
            'bucket lift %.2f  tilt %.2f rad' % (self.mstate.get('lift', 0.0), self.mstate.get('tilt', 0.0)),
            '',
            'LOCALISED' if L.get('localized') else ('initialised (uncertain)' if L.get('initialized') else
                                                     'NOT LOCALISED - looking for markers'),
            ('pose (%.2f, %.2f) yaw %.0f deg' % (pose[0], pose[1], math.degrees(pose[2]))) if pose else 'pose -',
            'sigma %.3f m / %.1f deg' % (L.get('sigma_xy', 99), L.get('sigma_yaw_deg', 999)),
            'markers in view: %s   last fix %s' % (vis, ('%.1f s ago' % L['last_fix_age'])
                                                     if L.get('last_fix_age') is not None else '-'),
            'fixes %d  (%s)  imu %s' % (L.get('n_fixes', 0), L.get('last_result', '-'), L.get('imu', False)),
        ]
        self.r.draw_status(img, lines)
        if self.show:
            cv2.imshow('rover_cat virtual map', img)
            cv2.waitKey(1)
        if self.img_pub.get_subscription_count() > 0:
            self.img_pub.publish(numpy_to_image(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), None, 'map', Image))
        self.n += 1
        if self.save_path and self.n % 10 == 0:
            cv2.imwrite(self.save_path, img)


def main():
    rclpy.init()
    node = MapViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
