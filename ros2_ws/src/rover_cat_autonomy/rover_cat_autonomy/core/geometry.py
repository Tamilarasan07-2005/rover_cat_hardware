"""Small SE(2)/SE(3) helpers shared by every module (numpy only, no ROS)."""
import math

import numpy as np


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


# ── SE(2): poses are (x, y, yaw) tuples ─────────────────────────────────────
def se2_compose(a, b):
    """a ⊕ b : express pose b (given in frame a) in a's parent frame."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(at + bt))


def se2_inverse(a):
    ax, ay, at = a
    c, s = math.cos(at), math.sin(at)
    return (-c * ax - s * ay, s * ax - c * ay, wrap_angle(-at))


def se2_between(a, b):
    """Relative motion from pose a to pose b, expressed in a's frame."""
    return se2_compose(se2_inverse(a), b)


def se2_transform_points(pose, pts):
    """Transform Nx2 points from the pose's local frame into its parent frame."""
    x, y, t = pose
    c, s = math.cos(t), math.sin(t)
    pts = np.asarray(pts, dtype=float)
    out = np.empty_like(pts)
    out[:, 0] = x + c * pts[:, 0] - s * pts[:, 1]
    out[:, 1] = y + s * pts[:, 0] + c * pts[:, 1]
    return out


# ── SE(3) ───────────────────────────────────────────────────────────────────
def rpy_to_matrix(roll, pitch, yaw):
    """URDF/ROS convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def make_T(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def inv_T(T):
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def T_from_se2(pose, z=0.0):
    x, y, t = pose
    return make_T(rpy_to_matrix(0.0, 0.0, t), [x, y, z])


def se2_from_T(T):
    """Project a 3-D pose onto the ground plane: (x, y, yaw of the body x-axis)."""
    return (float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0]))


# Rotation from a ROS camera *link* frame (x fwd, y left, z up) to its optical
# frame (z fwd, x right, y down) -> rpy(-pi/2, 0, -pi/2), the same joint that
# rover_cat.urdf uses for camera_optical_joint.
R_LINK_OPTICAL = rpy_to_matrix(-math.pi / 2, 0.0, -math.pi / 2)


def camera_extrinsics(mount_xyz, mount_rpy):
    """T_base_optical: maps points in the camera optical frame into base_link."""
    T_base_link = make_T(rpy_to_matrix(*mount_rpy), mount_xyz)
    return T_base_link @ make_T(R_LINK_OPTICAL)
