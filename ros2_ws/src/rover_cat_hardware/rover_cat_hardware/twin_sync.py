#!/usr/bin/env python3
"""
twin_sync (runs on the LAPTOP): makes the Gazebo model follow the real rover.

  /robot_pose   (map frame, from aruco_localizer on the Jetson)   -> Gazebo set_pose of `rover_cat`
  /odom         (odom frame, fallback before the first marker fix; placed at `odom_origin`)
  /joint_states (bucket_lift_joint / bucket_tilt_joint from bucket_driver)
                -> /twin/bucket_lift/cmd_pos, /twin/bucket_tilt/cmd_pos (bridged to the Gazebo joint controllers)

The Gazebo world frame is the arena map frame of the simulation (arena.yaml), so a pose from
the real localiser drops straight into the simulated arena.  Gazebo here is a VIEWER only:
twin.launch.py bridges nothing from Gazebo back to ROS, so the simulated camera / odom / IMU can
never reach the real robot's nodes.

set_pose is done with the `ign service` command line (Fortress has no Python transport API);
one call is kept in flight at a time, at up to `rate` Hz.
"""
import math
import shutil
import subprocess

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TwinSync(Node):
    def __init__(self):
        super().__init__('twin_sync')
        d = self.declare_parameter
        d('world', 'caterpillar_arena')
        d('model', 'rover_cat')
        d('rate', 10.0)
        d('z', 0.44)                         # base_link height above the sand in the sim world
        d('pose_timeout', 1.0)
        d('odom_origin', [-3.5, 1.5, 0.0])   # where /odom (0,0,0) is drawn before the first marker fix
        d('ign_cmd', 'ign')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.cmd = shutil.which(g('ign_cmd')) or shutil.which('gz')
        if self.cmd is None:
            self.get_logger().error('neither `ign` nor `gz` found - is Gazebo Fortress installed?')
        self.map_pose = None
        self.map_t = None
        self.odom_pose = None
        self.proc = None
        self.last_sent = None
        self.create_subscription(PoseWithCovarianceStamped, '/robot_pose', self.on_map_pose, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.lift_pub = self.create_publisher(Float64, '/twin/bucket_lift/cmd_pos', 10)
        self.tilt_pub = self.create_publisher(Float64, '/twin/bucket_tilt/cmd_pos', 10)
        self.create_timer(1.0 / float(g('rate')), self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map_pose(self, msg):
        p = msg.pose.pose
        self.map_pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.map_t = self.now()

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom_pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == 'bucket_lift_joint':
                self.lift_pub.publish(Float64(data=float(pos)))
            elif name == 'bucket_tilt_joint':
                self.tilt_pub.publish(Float64(data=float(pos)))

    def current(self):
        if self.map_pose is not None and self.now() - self.map_t < self.g('pose_timeout'):
            return self.map_pose
        if self.odom_pose is not None:
            ox, oy, oyaw = self.g('odom_origin')
            x, y, yaw = self.odom_pose
            c, s = math.cos(oyaw), math.sin(oyaw)
            return (ox + c * x - s * y, oy + s * x + c * y, oyaw + yaw)
        return None

    def tick(self):
        if self.cmd is None:
            return
        if self.proc is not None and self.proc.poll() is None:
            return                                   # previous call still running
        pose = self.current()
        if pose is None:
            return
        if self.last_sent is not None and all(abs(a - b) < 1e-3 for a, b in zip(pose, self.last_sent)):
            return
        x, y, yaw = pose
        req = ('name: "%s", position: {x: %.4f, y: %.4f, z: %.4f}, '
               'orientation: {x: 0, y: 0, z: %.6f, w: %.6f}' % (
                   self.g('model'), x, y, self.g('z'), math.sin(yaw / 2), math.cos(yaw / 2)))
        self.proc = subprocess.Popen(
            [self.cmd, 'service', '-s', '/world/%s/set_pose' % self.g('world'),
             '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
             '--timeout', '300', '--req', req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.last_sent = pose


def main():
    rclpy.init()
    node = TwinSync()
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
