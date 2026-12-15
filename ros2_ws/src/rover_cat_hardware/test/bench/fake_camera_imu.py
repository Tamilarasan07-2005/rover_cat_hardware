#!/usr/bin/env python3
"""Publishes a still D455 IMU (/camera/camera/imu, optical frame) so imu_rover_node and
rover_odom_node run on the bench."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class FakeImu(Node):
    def __init__(self):
        super().__init__('fake_camera_imu')
        self.pub = self.create_publisher(Imu, '/camera/camera/imu', 50)
        self.create_timer(0.005, self.tick)

    def tick(self):
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'camera_imu_optical_frame'
        m.linear_acceleration.y = -9.80665    # optical y points down
        self.pub.publish(m)


rclpy.init()
rclpy.spin(FakeImu())
