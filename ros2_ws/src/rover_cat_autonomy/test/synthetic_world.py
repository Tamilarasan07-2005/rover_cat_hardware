"""Tiny software renderer for the arena SDF (test-only).

Parses box / cylinder / plane visuals from the generated world, ray-casts a
pinhole camera with a z-buffer and returns an RGB image and a planar depth
image.  Used to test marker detection, the ground-constrained pose solver and
the depth obstacle mapper against the *same* world file Gazebo loads.
"""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from rover_cat_autonomy.core.geometry import make_T, rpy_to_matrix


def _pose(el):
    if el is None or not (el.text or '').strip():
        return np.eye(4)
    v = [float(x) for x in el.text.split()]
    return make_T(rpy_to_matrix(v[3], v[4], v[5]), v[:3])


def _box_faces(size):
    h = np.asarray(size) / 2.0
    faces = []
    E = np.eye(3)
    for a in range(3):
        for s in (1, -1):
            b, c = (a + 1) % 3, (a + 2) % 3
            if s < 0:
                b, c = c, b
            ctr = s * h[a] * E[a]
            hb, hc = h[b] * E[b], h[c] * E[c]
            faces.append(np.array([ctr - hb - hc, ctr + hb - hc, ctr + hb + hc, ctr - hb + hc]))
    return faces


def _cyl_faces(r, L, n=20):
    ang = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([r * np.cos(ang), r * np.sin(ang)], 1)
    faces = []
    for k in range(n):
        a, b = ring[k], ring[(k + 1) % n]
        faces.append(np.array([[a[0], a[1], -L / 2], [b[0], b[1], -L / 2], [b[0], b[1], L / 2], [a[0], a[1], L / 2]]))
    faces.append(np.array([[p[0], p[1], L / 2] for p in ring]))
    faces.append(np.array([[p[0], p[1], -L / 2] for p in ring[::-1]]))
    return faces


def load_faces(sdf_path, skip_models=('zone_markings',)):
    root = ET.parse(sdf_path).getroot()
    world = root.find('world')
    out = []
    for model in world.findall('model'):
        if model.get('name') in skip_models:
            continue
        Tm = _pose(model.find('pose'))
        for link in model.findall('link'):
            Tl = Tm @ _pose(link.find('pose'))
            for vis in link.findall('visual'):
                Tv = Tl @ _pose(vis.find('pose'))
                g = vis.find('geometry')
                mat = vis.find('material')
                col = (0.5, 0.5, 0.5)
                if mat is not None and mat.find('diffuse') is not None:
                    col = tuple(float(x) for x in mat.find('diffuse').text.split()[:3])
                if g.find('box') is not None:
                    fl = _box_faces([float(x) for x in g.find('box/size').text.split()])
                elif g.find('cylinder') is not None:
                    fl = _cyl_faces(float(g.find('cylinder/radius').text), float(g.find('cylinder/length').text))
                elif g.find('plane') is not None:
                    sx, sy = [float(x) for x in g.find('plane/size').text.split()]
                    fl = [np.array([[-sx / 2, -sy / 2, 0], [sx / 2, -sy / 2, 0], [sx / 2, sy / 2, 0], [-sx / 2, sy / 2, 0]])]
                else:
                    continue
                for f in fl:
                    V = (Tv[:3, :3] @ f.T).T + Tv[:3, 3]
                    n = np.cross(V[1] - V[0], V[2] - V[0])
                    nn = np.linalg.norm(n)
                    if nn < 1e-12:
                        continue
                    out.append((V, n / nn, np.array(col)))
    return out


class SyntheticCamera:
    def __init__(self, faces, width, height, fx, fy, cx, cy, near=0.05, far=50.0,
                 light_dir=(-0.5, 0.3, -0.9), ambient=0.45, diffuse=0.9, bg=(0.02, 0.02, 0.06)):
        self.faces = faces
        self.w, self.h = width, height
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.near, self.far = near, far
        L = -np.asarray(light_dir, float)
        self.L = L / np.linalg.norm(L)
        self.amb, self.dif = ambient, diffuse
        self.bg = np.array(bg)
        vv, uu = np.mgrid[0:height, 0:width]
        self.rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1)

    def render(self, T_map_opt, want_color=True):
        R, O = T_map_opt[:3, :3], T_map_opt[:3, 3]
        H, W = self.h, self.w
        zbuf = np.full((H, W), np.inf)
        img = np.tile(self.bg, (H, W, 1)) if want_color else None
        for V, n, col in self.faces:
            if np.dot(n, O - V[0]) <= 1e-9:
                continue                                    # back face
            pc = (V - O) @ R                                # into optical frame
            if np.all(pc[:, 2] < self.near) or np.min(np.linalg.norm(pc, axis=1)) > self.far + 10:
                continue
            if np.all(pc[:, 2] > self.near):
                u = self.fx * pc[:, 0] / pc[:, 2] + self.cx
                v = self.fy * pc[:, 1] / pc[:, 2] + self.cy
                u0, u1 = int(max(0, np.floor(u.min()))), int(min(W, np.ceil(u.max()) + 1))
                v0, v1 = int(max(0, np.floor(v.min()))), int(min(H, np.ceil(v.max()) + 1))
                if u0 >= u1 or v0 >= v1:
                    continue
            else:
                u0, u1, v0, v1 = 0, W, 0, H
            d = self.rays[v0:v1, u0:u1] @ R.T              # world ray dirs (optical z = 1)
            denom = d @ n
            with np.errstate(divide='ignore', invalid='ignore'):
                t = np.dot(n, V[0] - O) / denom
            P = O + d * t[..., None]
            inside = (t > self.near) & (t < zbuf[v0:v1, u0:u1])
            k = len(V)
            for i in range(k):
                e = V[(i + 1) % k] - V[i]
                inside &= (np.cross(e, P - V[i]) @ n) >= -1e-9
            if not np.any(inside):
                continue
            zb = zbuf[v0:v1, u0:u1]
            zb[inside] = t[inside]
            if want_color:
                shade = self.amb + self.dif * max(0.0, float(np.dot(n, self.L)))
                img[v0:v1, u0:u1][inside] = np.clip(col * shade, 0, 1)
        depth = zbuf.astype(np.float32)
        depth[~np.isfinite(depth)] = np.inf
        rgb = (img * 255).astype(np.uint8) if want_color else None
        return rgb, depth


def make_camera(faces, cam_model, scale=1.0):
    return SyntheticCamera(faces, int(cam_model.width * scale), int(cam_model.height * scale),
                           cam_model.fx * scale, cam_model.fy * scale, cam_model.cx * scale, cam_model.cy * scale,
                           near=cam_model.near)


def render_rgb_ss(faces, cam_model, T, ss=2):
    """Supersampled colour render (anti-aliased like a real renderer)."""
    cam = make_camera(faces, cam_model, ss)
    rgb, _ = cam.render(T)
    return cv2.resize(rgb, (cam_model.width, cam_model.height), interpolation=cv2.INTER_AREA)
