#!/usr/bin/env python3
"""
telemetry_relay: small, throttled JPEG copies of the camera for the laptop.

Rule book (Communication System Requirements 16): the link must average no more than
4,000 kbps.  Raw RealSense images are 7-9 MB/s each, so the laptop must never subscribe
to /camera/camera/... directly.  This node runs on the Jetson, subscribes locally and
publishes small JPEGs that RViz / rqt_image_view on the laptop can show:

    /viz/camera/image/compressed   colour (or /aruco/debug_image with the detections), default 2 Hz, 320x240
    /viz/depth/image/compressed    depth as a colour map, default 1 Hz (off with depth_rate: 0)

At the defaults this is roughly 2 x 15 kB + 12 kB per second, about 350 kbps.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from rover_cat_autonomy.nodes.ros_utils import image_to_numpy

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


class TelemetryRelay(Node):
    def __init__(self):
        super().__init__('telemetry_relay')
        d = self.declare_parameter
        d('color_topic', '/camera/camera/color/image_raw')   # or /aruco/debug_image
        d('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw')
        d('color_rate', 2.0)
        d('depth_rate', 1.0)
        d('width', 320)
        d('jpeg_quality', 50)
        d('depth_max_m', 4.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.last = {'c': 0.0, 'd': 0.0}
        self.color_pub = self.create_publisher(CompressedImage, '/viz/camera/image/compressed', 1)
        self.depth_pub = self.create_publisher(CompressedImage, '/viz/depth/image/compressed', 1)
        if g('color_rate') > 0:
            self.create_subscription(Image, g('color_topic'), self.on_color, SENSOR_QOS)
        if g('depth_rate') > 0:
            self.create_subscription(Image, g('depth_topic'), self.on_depth, SENSOR_QOS)

    def _due(self, key, rate):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last[key] < 1.0 / rate:
            return False
        self.last[key] = now
        return True

    def _publish(self, pub, bgr, header):
        w = int(self.g('width'))
        if bgr.shape[1] > w:
            h = int(round(bgr.shape[0] * w / bgr.shape[1]))
            bgr = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(self.g('jpeg_quality'))])
        if not ok:
            return
        m = CompressedImage()
        m.header = header
        m.format = 'jpeg'
        m.data = buf.tobytes()
        pub.publish(m)

    def on_color(self, msg):
        if self.color_pub.get_subscription_count() == 0 or not self._due('c', self.g('color_rate')):
            return
        try:
            rgb = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        bgr = rgb[:, :, ::-1] if rgb.ndim == 3 else cv2.cvtColor(rgb, cv2.COLOR_GRAY2BGR)
        self._publish(self.color_pub, np.ascontiguousarray(bgr), msg.header)

    def on_depth(self, msg):
        if self.depth_pub.get_subscription_count() == 0 or not self._due('d', self.g('depth_rate')):
            return
        try:
            depth = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        d8 = np.clip(np.nan_to_num(depth) / float(self.g('depth_max_m')) * 255.0, 0, 255).astype(np.uint8)
        vis = cv2.applyColorMap(255 - d8, cv2.COLORMAP_JET)
        vis[d8 == 0] = 0
        self._publish(self.depth_pub, vis, msg.header)


def main():
    rclpy.init()
    node = TelemetryRelay()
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
