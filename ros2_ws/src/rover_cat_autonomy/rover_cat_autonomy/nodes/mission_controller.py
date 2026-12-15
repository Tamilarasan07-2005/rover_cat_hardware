#!/usr/bin/env python3
"""mission_controller - plans and drives excavate -> dump cycles.

subscribes  /localization/status  (pose, uncertainty, dead-reckoning, visible markers)
            /virtual_map          (obstacles seen so far)
publishes   /cmd_vel              (geometry_msgs/Twist)    -> DiffDrive
            /bucket_lift/cmd_pos  (std_msgs/Float64, rad)  -> JointPositionController
            /bucket_tilt/cmd_pos  (std_msgs/Float64, rad)
            /mission/state        (std_msgs/String, JSON)
            /mission/path         (nav_msgs/Path)
services    /mission/start, /mission/stop  (std_srvs/Trigger)

Do not run the keyboard teleop at the same time: both publish /cmd_vel.
"""
import json

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from rover_cat_autonomy.core.arena import ArenaConfig
from rover_cat_autonomy.core.mission import DEFAULTS, Inputs, Mission
from rover_cat_autonomy.nodes.ros_utils import default_arena_config

MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_controller')
        self.declare_parameter('arena_config', default_arena_config())
        self.declare_parameter('control_rate', 10.0)
        self.declare_parameter('status_timeout', 0.6)
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        params = {k: self.get_parameter(k).value for k in DEFAULTS}
        self.cfg = ArenaConfig.load(self.get_parameter('arena_config').value)
        self.mission = Mission(self.cfg, params, log=lambda s: self.get_logger().info(s))
        self.timeout = self.get_parameter('status_timeout').value

        self.status = None
        self.status_rx = None          # node-clock time the last status arrived
        self.map_version = 0
        self._map_hash = None

        self.create_subscription(String, '/localization/status', self.on_status, 10)
        self.create_subscription(OccupancyGridMsg, '/virtual_map', self.on_map, MAP_QOS)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift_pub = self.create_publisher(Float64, '/bucket_lift/cmd_pos', 10)
        self.tilt_pub = self.create_publisher(Float64, '/bucket_tilt/cmd_pos', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.path_pub = self.create_publisher(Path, '/mission/path', 2)
        self.create_service(Trigger, '/mission/start', self.on_start)
        self.create_service(Trigger, '/mission/stop', self.on_stop)
        self.create_timer(1.0 / self.get_parameter('control_rate').value, self.tick)
        self.create_timer(1.0, self.publish_path)
        self.get_logger().info('mission_controller ready (state %s, init_search=%s, max_cycles=%s)' % (
            self.mission.state, params['init_search'], params['max_cycles']))

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_rx = self.get_clock().now()
        except ValueError:
            pass

    def on_map(self, msg):
        data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        spec = self.mission.spec
        if data.shape != (spec.height, spec.width) or abs(msg.info.resolution - spec.res) > 1e-6:
            self.get_logger().error('virtual_map size/resolution does not match the mission grid',
                                    throttle_duration_sec=10.0)
            return
        occ = data >= 50
        h = hash(occ.tobytes())
        if h != self._map_hash:
            self._map_hash = h
            self.map_version += 1
        self.mission.set_occupancy(occ, self.map_version, seen_mask=data >= 0)

    def on_start(self, req, res):
        res.success = self.mission.start()
        res.message = 'mission started' if res.success else 'already running (%s)' % self.mission.state
        return res

    def on_stop(self, req, res):
        self.mission.stop()
        self.cmd_pub.publish(Twist())
        res.success = True
        res.message = 'mission stopped'
        return res

    def tick(self):
        s = self.status
        stale = s is None or self.status_rx is None or \
            (self.get_clock().now() - self.status_rx).nanoseconds * 1e-9 > self.timeout
        if stale:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('no /localization/status - holding still', throttle_duration_sec=5.0)
            return
        inp = Inputs(t=float(s['stamp']), pose=tuple(s['pose']) if s.get('pose') else None,
                     localized=bool(s.get('localized')), sigma_xy=float(s.get('sigma_xy', 99.0)),
                     dr_pose=tuple(s['dr_pose']), visible_ids=list(s.get('visible', [])),
                     last_fix_t=s.get('last_fix_t'))
        cmd = self.mission.update(inp)
        tw = Twist()
        tw.linear.x = float(cmd.v)
        tw.angular.z = float(cmd.w)
        self.cmd_pub.publish(tw)
        self.lift_pub.publish(Float64(data=float(cmd.lift)))
        self.tilt_pub.publish(Float64(data=float(cmd.tilt)))
        m = self.mission
        self.state_pub.publish(String(data=json.dumps({
            'state': m.state, 'status': m.status, 'cycle': m.cycle,
            'goal': list(m.goal) if m.goal else None, 'v': cmd.v, 'w': cmd.w,
            'lift': cmd.lift, 'tilt': cmd.tilt,
            'safety_stops': m.safety_stops, 'safety': m.safety_info})))

    def publish_path(self):
        path = self.mission.path
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for x, y in (path or []):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def halt(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.halt()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
