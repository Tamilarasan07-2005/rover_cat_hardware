"""Arena / robot / camera / marker description loaded from config/arena.yaml.

Everything here is *prior* knowledge that the rules allow the robot to have:
arena size, zone boundaries, where the team taped its own markers, and the
robot's own geometry.  Boulder and crater positions are deliberately NOT part
of this file (rule: teams may not upload obstacle locations).
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np
import yaml

from .geometry import camera_extrinsics, se2_transform_points


@dataclass
class Rect:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @classmethod
    def from_dict(cls, d):
        return cls(float(d['x_min']), float(d['x_max']),
                   float(d['y_min']), float(d['y_max']))

    def contains(self, x, y, margin=0.0):
        return (self.x_min + margin <= x <= self.x_max - margin and
                self.y_min + margin <= y <= self.y_max - margin)

    @property
    def center(self):
        return (0.5 * (self.x_min + self.x_max), 0.5 * (self.y_min + self.y_max))

    @property
    def corners(self):
        return np.array([[self.x_min, self.y_min], [self.x_max, self.y_min],
                         [self.x_max, self.y_max], [self.x_min, self.y_max]])


@dataclass
class Marker:
    """A square fiducial stuck flat on a vertical wall.

    `normal_yaw` is the direction the printed face looks at (out of the wall,
    towards the robot).  Marker axes follow OpenCV's convention:
    x = right (as seen by someone facing the marker), y = up, z = normal.
    """
    id: int
    center: np.ndarray       # (3,) metres, map frame
    normal_yaw: float        # radians
    wall: str = ''

    @property
    def normal(self):
        return np.array([math.cos(self.normal_yaw), math.sin(self.normal_yaw), 0.0])

    @property
    def up(self):
        return np.array([0.0, 0.0, 1.0])

    @property
    def right(self):
        return np.cross(self.up, self.normal)

    def corners(self, size):
        """World corners in ArUco order: TL, TR, BR, BL (4x3)."""
        h = 0.5 * size
        c, r, u = self.center, self.right, self.up
        return np.array([c - r * h + u * h, c + r * h + u * h,
                         c + r * h - u * h, c - r * h - u * h])

    def T_map_marker(self):
        T = np.eye(4)
        T[:3, 0] = self.right
        T[:3, 1] = self.up
        T[:3, 2] = self.normal
        T[:3, 3] = self.center
        return T


@dataclass
class CameraModel:
    width: int
    height: int
    hfov: float
    near: float = 0.1
    far: float = 50.0
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0

    def __post_init__(self):
        if self.fx <= 0.0:
            # Gazebo / ignition pinhole: square pixels, principal point at centre
            self.fx = self.width / (2.0 * math.tan(self.hfov / 2.0))
            self.fy = self.fx
            self.cx = self.width / 2.0
            self.cy = self.height / 2.0

    @property
    def K(self):
        return np.array([[self.fx, 0.0, self.cx],
                         [0.0, self.fy, self.cy],
                         [0.0, 0.0, 1.0]])

    def update_from_K(self, k9, width, height):
        self.fx, self.fy, self.cx, self.cy = k9[0], k9[4], k9[2], k9[5]
        self.width, self.height = int(width), int(height)

    @classmethod
    def from_dict(cls, d):
        return cls(int(d['width']), int(d['height']), float(d['hfov']),
                   float(d.get('near', 0.1)), float(d.get('far', 50.0)))


@dataclass
class RobotModel:
    front: float = 0.70          # base_link -> front of bucket (m)
    back: float = 0.30           # base_link -> rear bumper (m)
    half_width: float = 0.34
    rotation_center_x: float = 0.12   # skid-steer turning centre ahead of base_link
    rotation_center_y: float = 0.0    # ... and to the left of it (small, from calibration)
    base_height: float = 0.43    # base_link above the sand

    def footprint_local(self, pad=0.0):
        f, b, w = self.front + pad, self.back + pad, self.half_width + pad
        return np.array([[f, w], [f, -w], [-b, -w], [-b, w]])

    def footprint_world(self, pose, pad=0.0):
        return se2_transform_points(pose, self.footprint_local(pad))

    @property
    def swing_radius(self):
        """Radius swept when turning in place about the rotation centre."""
        pts = self.footprint_local()
        pts[:, 0] -= self.rotation_center_x
        return float(np.max(np.hypot(pts[:, 0], pts[:, 1])))


@dataclass
class ArenaConfig:
    arena: Rect
    zones: Dict[str, Rect]
    markers: List[Marker]
    marker_size: float
    marker_plate: float
    dictionary: str
    robot: RobotModel
    color_cam: CameraModel
    depth_cam: CameraModel
    mount_xyz: List[float]
    mount_rpy: List[float]
    mission: dict = field(default_factory=dict)
    raw: dict = field(default_factory=dict)

    # ---------------------------------------------------------------------
    @classmethod
    def load(cls, path):
        with open(path, 'r') as f:
            d = yaml.safe_load(f)
        return cls.from_dict(d)

    @classmethod
    def from_dict(cls, d):
        zones = {k: Rect.from_dict(v) for k, v in d['zones'].items()}
        m = d['markers']
        off = float(m.get('surface_offset', 0.0))
        markers = []
        for e in m['list']:
            nyaw = math.radians(float(e['normal_yaw_deg']))
            # yaml stores where the marker touches the wall; the solver needs
            # the printed surface, which stands `surface_offset` off the wall.
            c = np.array([e['x'] + off * math.cos(nyaw), e['y'] + off * math.sin(nyaw), e['z']],
                         dtype=float)
            markers.append(Marker(int(e['id']), c, nyaw, e.get('wall', '')))
        r = d.get('robot', {})
        robot = RobotModel(**{k: float(v) for k, v in r.items()})
        cam = d['camera']
        return cls(arena=Rect.from_dict(d['arena']), zones=zones, markers=markers,
                   marker_size=float(m['size']), marker_plate=float(m['plate_size']),
                   dictionary=str(m.get('dictionary', 'DICT_4X4_50')),
                   robot=robot,
                   color_cam=CameraModel.from_dict(cam['color']),
                   depth_cam=CameraModel.from_dict(cam['depth']),
                   mount_xyz=[float(v) for v in cam['mount_xyz']],
                   mount_rpy=[float(v) for v in cam.get('mount_rpy', [0, 0, 0])],
                   mission=d.get('mission', {}), raw=d)

    # ---------------------------------------------------------------------
    def marker_by_id(self, mid) -> Optional[Marker]:
        for mk in self.markers:
            if mk.id == mid:
                return mk
        return None

    def T_base_optical(self):
        return camera_extrinsics(self.mount_xyz, self.mount_rpy)

    def camera_height(self):
        return self.robot.base_height + self.mount_xyz[2]

    def zone_of(self, x, y):
        for name in ('start', 'construction', 'excavation'):
            if name in self.zones and self.zones[name].contains(x, y):
                return name
        return 'obstacle' if self.arena.contains(x, y) else 'outside'


# ── Marker visibility model (used for placement analysis and active re-localisation)
def marker_visibility(cfg: ArenaConfig, T_map_optical, marker: Marker,
                      cam: Optional[CameraModel] = None, min_px=22.0,
                      max_view_angle_deg=65.0, border_px=4.0):
    """Predict whether `marker` would be detected from a camera pose.

    Returns (visible, apparent_size_px, distance_m, view_angle_deg).
    Visible = all 4 corners inside the image, marker facing the camera within
    `max_view_angle_deg`, and the smaller projected edge >= `min_px` pixels
    (4x4 ArUco = 6x6 cells -> ~3.5 px/cell, a safe detection limit).
    """
    cam = cam or cfg.color_cam
    cam_pos = T_map_optical[:3, 3]
    to_cam = cam_pos - marker.center
    dist = float(np.linalg.norm(to_cam))
    if dist < 1e-6:
        return False, 0.0, dist, 90.0
    cosang = float(np.dot(to_cam / dist, marker.normal))
    view_angle = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
    if cosang <= 0.0 or view_angle > max_view_angle_deg:
        return False, 0.0, dist, view_angle
    R = T_map_optical[:3, :3]
    pts = (marker.corners(cfg.marker_size) - cam_pos) @ R  # world -> optical
    if np.any(pts[:, 2] < cam.near):
        return False, 0.0, dist, view_angle
    u = cam.fx * pts[:, 0] / pts[:, 2] + cam.cx
    v = cam.fy * pts[:, 1] / pts[:, 2] + cam.cy
    inside = np.all((u > border_px) & (u < cam.width - border_px) &
                    (v > border_px) & (v < cam.height - border_px))
    edges = [math.hypot(u[(i + 1) % 4] - u[i], v[(i + 1) % 4] - v[i]) for i in range(4)]
    size_px = float(min(edges))
    return bool(inside and size_px >= min_px), size_px, dist, view_angle
