#!/usr/bin/env python3
"""
Real-camera versions of the simulation's aruco_localizer and obstacle_mapper.

The simulation nodes are reused as they are (subclassed, not edited).  Two things differ
between Gazebo and a real D455, and only those are changed here:

1. camera_info is TRUSTED.  The simulation nodes reject a camera_info whose K does not match
   arena.yaml (needed for an Ignition Fortress bug).  The real D455 reports its own factory
   calibration, which is always better than a value typed into a YAML file.

2. Lens distortion is CORRECTED.  Gazebo cameras are perfect pinholes, so the simulation ignores
   distortion.  The real D455 colour lens is not: near the image edges the error reaches ~10 px at
   640x480, enough for marker fixes to be rejected (max_rms_px 2.5) or biased by several cm.
   librealsense reports the colour lens as Brown-Conrady or as *inverse* Brown-Conrady depending
   on model / firmware, and camera_info does not always say which.  So the localiser tries all
   three corrections (none, forward, inverse) on the first frames that show markers, keeps the one
   with the smallest reprojection error, logs it and publishes it on /camera_model/distortion_mode.
   The mapper uses the same correction for its depth rays (aligned depth = colour camera geometry).
   Force a mode with the parameter distortion_mode: none | forward | inverse (default auto).
"""
import statistics

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rover_cat_autonomy.nodes.aruco_localizer import ArucoLocalizer
from rover_cat_autonomy.nodes.obstacle_mapper import ObstacleMapperNode

LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
MODES = ('none', 'forward', 'inverse')


def undistort_px(uv, K, D, mode):
    """Distorted pixel coords (N,2) -> ideal pinhole pixel coords (N,2) with the same K."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    if mode == 'none' or D is None or not np.any(np.abs(D) > 1e-9):
        return uv
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    if mode == 'forward':        # OpenCV / plumb_bob: solve distorted = f(ideal)
        n = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, np.asarray(D, dtype=np.float64)).reshape(-1, 2)
    else:                        # librealsense inverse Brown-Conrady: ideal = f(distorted)
        k1, k2, p1, p2, k3 = (list(D) + [0.0] * 5)[:5]
        x, y = (uv[:, 0] - cx) / fx, (uv[:, 1] - cy) / fy
        r2 = x * x + y * y
        f = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        n = np.stack([x * f + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                      y * f + 2 * p2 * x * y + p1 * (r2 + 2 * y * y)], axis=1)
    return np.stack([n[:, 0] * fx + cx, n[:, 1] * fy + cy], axis=1)


class _UndistortingDetector:
    """Wraps the simulation's ArucoDetector: same detections, corners corrected for the lens."""

    def __init__(self, node, base):
        self.node, self.base = node, base

    def __getattr__(self, name):
        return getattr(self.base, name)

    def detect(self, gray):
        dets = self.base.detect(gray)
        n = self.node
        if not dets or n.D is None:
            return dets
        K = n.cfg.color_cam.K
        if n.mode is None:
            n.evaluate_modes(dets, K)
        mode = n.mode or 'none'      # until the lens model is known, don't guess
        return [(i, undistort_px(c, K, n.D, mode)) for i, c in dets]


class ArucoLocalizerHW(ArucoLocalizer):
    def __init__(self):
        self.D = None
        self.mode = None
        self._trials = {m: [] for m in MODES}
        super().__init__()
        self.declare_parameter('distortion_mode', 'auto')
        self.declare_parameter('distortion_trial_frames', 15)
        forced = self.get_parameter('distortion_mode').value
        if forced in MODES:
            self.mode = forced
        self.mode_pub = self.create_publisher(String, '/camera_model/distortion_mode', LATCHED)
        self.detector = _UndistortingDetector(self, self.detector)
        if self.mode:
            self.mode_pub.publish(String(data=self.mode))

    def on_info(self, msg):
        if msg.k[0] <= 0 or self.got_info:
            return
        self.cfg.color_cam.update_from_K(msg.k, msg.width, msg.height)
        self.D = np.array(msg.d[:5], dtype=np.float64) if len(msg.d) >= 4 else None
        self.got_info = True
        self.get_logger().info('REAL colour intrinsics: fx %.1f fy %.1f cx %.1f cy %.1f (%dx%d), model %s, D %s' % (
            msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height, msg.distortion_model,
            np.round(self.D, 4).tolist() if self.D is not None else None))
        if self.D is None or not np.any(np.abs(self.D) > 1e-9):
            self._lock('none', 'camera reports no distortion')

    def _lock(self, mode, why):
        self.mode = mode
        self.mode_pub.publish(String(data=mode))
        self.get_logger().info('lens distortion correction: %s (%s)' % (mode, why))

    def evaluate_modes(self, dets, K):
        """Try every correction on this frame; after N frames keep the one with the lowest rms."""
        old = self.solver.max_rms
        self.solver.max_rms = 1e6
        try:
            res = {}
            for m in MODES:
                fix = self.solver.solve([(i, undistort_px(c, K, self.D, m)) for i, c in dets], prior=self.loc.pose)
                if fix is None:
                    return
                res[m] = fix.rms_px
        finally:
            self.solver.max_rms = old
        for m, r in res.items():
            self._trials[m].append(r)
        n = len(self._trials['none'])
        if n >= self.get_parameter('distortion_trial_frames').value:
            med = {m: statistics.median(v) for m, v in self._trials.items()}
            best = min(med, key=med.get)
            self._lock(best, 'median reprojection error px: ' +
                       ', '.join('%s %.2f' % (m, med[m]) for m in MODES))


class ObstacleMapperHW(ObstacleMapperNode):
    def __init__(self):
        self.D = None
        self.dist_mode = 'forward'
        super().__init__()
        self.create_subscription(String, '/camera_model/distortion_mode', self.on_mode, LATCHED)
        mapper, node = self.mapper, self

        orig_prepare = mapper._prepare

        def prepare(h, w):
            if mapper._shape == (h, w):
                return
            orig_prepare(h, w)
            if node.D is None or node.dist_mode == 'none':
                return
            cam, s = mapper.cam, mapper.stride
            vv, uu = np.mgrid[0:h:s, 0:w:s]
            K = np.array([[cam.fx, 0, cam.cx], [0, cam.fy, cam.cy], [0, 0, 1.0]])
            ideal = undistort_px(np.stack([uu.ravel(), vv.ravel()], 1).astype(np.float64), K, node.D, node.dist_mode)
            mapper._rays = (((ideal[:, 0] - cam.cx) / cam.fx).reshape(uu.shape),
                            ((ideal[:, 1] - cam.cy) / cam.fy).reshape(uu.shape))
        mapper._prepare = prepare

    def on_info(self, msg):
        if msg.k[0] <= 0 or self.got_info:
            return
        self.got_info = True
        self.mapper.cam.update_from_K(msg.k, msg.width, msg.height)
        self.D = np.array(msg.d[:5], dtype=np.float64) if len(msg.d) >= 4 else None
        self.mapper._shape = None
        self.get_logger().info('REAL depth intrinsics (aligned to colour): fx %.1f cx %.1f cy %.1f, D %s' % (
            msg.k[0], msg.k[2], msg.k[5], np.round(self.D, 4).tolist() if self.D is not None else None))

    def on_mode(self, msg):
        if msg.data in MODES and msg.data != self.dist_mode:
            self.dist_mode = msg.data
            self.mapper._shape = None
            self.get_logger().info('depth rays: lens correction %s' % msg.data)


def _run(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_localizer():
    _run(ArucoLocalizerHW)


def main_mapper():
    _run(ObstacleMapperHW)
