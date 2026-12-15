"""ROS helpers (no cv_bridge needed - avoids numpy/OpenCV ABI clashes on Humble)."""
import math
import os

import numpy as np


def default_arena_config():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('rover_cat_autonomy'), 'config', 'arena.yaml')
    except Exception:  # running from the source tree
        here = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        return os.path.join(here, 'config', 'arena.yaml')


def camera_info_plausible(k, width, height, cam, tol=0.15):
    """Is a CameraInfo K believable for this image size and the configured FOV?

    Ignition Fortress publishes the *depth* camera's camera_info with the default 320x240 / 60 deg
    intrinsics (fx 277, cx 160, cy 120) whatever the SDF says, while the depth image itself is
    640x360 / 87 deg.  Using that K squashes the ground into a slope and the mapper turned the whole
    field of view into obstacles.  Returns (ok, reason)."""
    fx, cx, cy = k[0], k[2], k[5]
    if fx <= 0:
        return False, 'fx <= 0'
    if abs(cx - width / 2.0) > tol * width or abs(cy - height / 2.0) > tol * height:
        return False, 'principal point (%.0f, %.0f) is not near the centre of a %dx%d image' % (cx, cy, width, height)
    fx_cfg = cam.fx * width / float(cam.width) if cam.width else fx
    if abs(fx - fx_cfg) > tol * fx_cfg:
        return False, 'fx %.1f does not match the configured FOV (fx %.1f)' % (fx, fx_cfg)
    return True, ''


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(t, msg_stamp):
    ns = int(round(t * 1e9))
    msg_stamp.sec, msg_stamp.nanosec = ns // 1000000000, ns % 1000000000
    return msg_stamp


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_numpy(msg):
    """sensor_msgs/Image -> numpy (RGB uint8 for colour, float32 metres for depth)."""
    enc = msg.encoding.lower()
    h, w = msg.height, msg.width
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if enc in ('rgb8', 'bgr8', 'r8g8b8', 'b8g8r8'):
        img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        if enc in ('bgr8', 'b8g8r8'):
            img = img[:, :, ::-1]
        return np.ascontiguousarray(img)
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, msg.step)[:, :w * 4].reshape(h, w, 4)[:, :, :3]
        if enc == 'bgra8':
            img = img[:, :, ::-1]
        return np.ascontiguousarray(img)
    if enc in ('mono8', '8uc1', 'l8'):
        return buf.reshape(h, msg.step)[:, :w].copy()
    if enc in ('32fc1', 'r_float32'):
        dt = np.dtype('>f4') if msg.is_bigendian else np.dtype('<f4')
        return np.frombuffer(bytes(msg.data), dtype=dt).reshape(h, msg.step // 4)[:, :w].astype(np.float32)
    if enc in ('16uc1', 'mono16'):
        dt = np.dtype('>u2') if msg.is_bigendian else np.dtype('<u2')
        return np.frombuffer(bytes(msg.data), dtype=dt).reshape(h, msg.step // 2)[:, :w].astype(np.float32) / 1000.0
    raise ValueError('unsupported image encoding %s' % msg.encoding)


def numpy_to_image(img, stamp=None, frame_id='', Image=None):
    """RGB uint8 numpy -> sensor_msgs/Image."""
    msg = Image()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'rgb8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(img).tobytes()
    return msg
