"""Top-down 'virtual map' drawing with OpenCV (shared by the viewer node and tools)."""
import math

import cv2
import numpy as np

from .arena import ArenaConfig

# BGR colours
C_BG = (28, 24, 22)
C_SAND = (118, 166, 194)
C_WALL = (150, 145, 140)
C_START = (90, 200, 90)
C_CONSTR = (190, 130, 110)
C_EXCAV = (200, 140, 240)
C_BERM = (40, 40, 220)
C_OBST = (30, 30, 30)
C_INFL = (90, 90, 230)
C_FREE = (150, 196, 218)
C_ROBOT = (255, 200, 0)
C_PATH = (0, 255, 255)
C_TEXT = (235, 235, 235)


class MapRenderer:
    def __init__(self, cfg: ArenaConfig, px_per_m=100, pad_m=0.35, panel_h=120):
        self.cfg = cfg
        self.s = float(px_per_m)
        a = cfg.arena
        self.x0 = a.x_min - pad_m
        self.y1 = a.y_max + pad_m
        self.W = int(round((a.x_max - a.x_min + 2 * pad_m) * self.s))
        self.H_map = int(round((a.y_max - a.y_min + 2 * pad_m) * self.s))
        self.panel_h = panel_h
        self.H = self.H_map + panel_h
        self._base = None

    # ── coordinates ─────────────────────────────────────────────────────
    def w2p(self, x, y):
        return (int(round((x - self.x0) * self.s)), int(round((self.y1 - y) * self.s)))

    def w2p_arr(self, pts):
        pts = np.asarray(pts, dtype=float)
        u = (pts[:, 0] - self.x0) * self.s
        v = (self.y1 - pts[:, 1]) * self.s
        return np.stack([u, v], axis=1).round().astype(np.int32)

    # ── static layout ───────────────────────────────────────────────────
    def _rect(self, img, r, color, alpha=None, thickness=-1):
        p0, p1 = self.w2p(r.x_min, r.y_max), self.w2p(r.x_max, r.y_min)
        if alpha is None:
            cv2.rectangle(img, p0, p1, color, thickness)
        else:
            over = img.copy()
            cv2.rectangle(over, p0, p1, color, -1)
            cv2.addWeighted(over, alpha, img, 1 - alpha, 0, img)

    def base_image(self):
        if self._base is None:
            img = np.full((self.H, self.W, 3), C_BG, np.uint8)
            a = self.cfg.arena
            wall = 0.1
            from .arena import Rect
            self._rect(img, Rect(a.x_min - wall, a.x_max + wall, a.y_min - wall, a.y_max + wall), C_WALL)
            self._rect(img, a, C_SAND)
            z = self.cfg.zones
            if 'start' in z:
                self._rect(img, z['start'], C_START, alpha=0.45)
            if 'construction' in z:
                self._rect(img, z['construction'], C_CONSTR, alpha=0.45)
            if 'excavation' in z:
                self._rect(img, z['excavation'], C_EXCAV, alpha=0.40)
            if 'berm' in z:
                self._rect(img, z['berm'], C_BERM, thickness=2)
            labels = {'start': 'START', 'construction': 'CONSTRUCTION', 'excavation': 'EXCAVATION'}
            for k, txt in labels.items():
                if k in z:
                    u, v = self.w2p(z[k].x_min + 0.30, z[k].y_max - 0.30)
                    cv2.putText(img, txt, (u, v + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
            u, v = self.w2p(-1.9, a.y_max - 0.12)
            cv2.putText(img, 'OBSTACLE ZONE', (u, v + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
            # 1 m grid ticks
            for gx in range(int(math.ceil(a.x_min)), int(math.floor(a.x_max)) + 1):
                p0, p1 = self.w2p(gx, a.y_min), self.w2p(gx, a.y_max)
                cv2.line(img, p0, p1, (105, 150, 175), 1)
            for gy in range(int(math.ceil(a.y_min)), int(math.floor(a.y_max)) + 1):
                p0, p1 = self.w2p(a.x_min, gy), self.w2p(a.x_max, gy)
                cv2.line(img, p0, p1, (105, 150, 175), 1)
            self.draw_markers(img)
            self._base = img
        return self._base.copy()

    def draw_markers(self, img, label=True, highlight=()):
        half = 0.5 * self.cfg.marker_plate
        for mk in self.cfg.markers:
            c = mk.center
            r = mk.right
            p0 = self.w2p(c[0] - r[0] * half, c[1] - r[1] * half)
            p1 = self.w2p(c[0] + r[0] * half, c[1] + r[1] * half)
            col = (0, 255, 0) if mk.id in highlight else (255, 255, 255)
            cv2.line(img, p0, p1, (0, 0, 0), 7)
            cv2.line(img, p0, p1, col, 3)
            if label:
                n = mk.normal
                u, v = self.w2p(c[0] + n[0] * 0.22, c[1] + n[1] * 0.22)
                cv2.putText(img, 'M%d' % mk.id, (u - 10, v + 5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (0, 0, 0), 2, cv2.LINE_AA)
                cv2.putText(img, 'M%d' % mk.id, (u - 10, v + 5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 1, cv2.LINE_AA)

    # ── dynamic layers ──────────────────────────────────────────────────
    def draw_grid(self, img, spec, occ, inflated=None):
        """occ: int8 HxW (-1 unknown, 0 free, 100 occupied), row 0 = spec.origin_y."""
        if occ is None:
            return
        a = self.cfg.arena
        # cell centres outside the arena are geofence - leave the walls visible
        jj, ii = np.mgrid[0:spec.height, 0:spec.width]
        xs = spec.origin_x + (ii + 0.5) * spec.res
        ys = spec.origin_y + (jj + 0.5) * spec.res
        inside = (xs > a.x_min) & (xs < a.x_max) & (ys > a.y_min) & (ys < a.y_max)
        layers = ((occ == 0, C_FREE, 0.35), (inflated, C_INFL, 0.30), (occ >= 50, C_OBST, 0.95))
        # pixel box covered by the grid
        u0 = int(round((spec.origin_x - self.x0) * self.s))
        v0 = int(round((self.y1 - (spec.origin_y + spec.height * spec.res)) * self.s))
        gw = int(round(spec.width * spec.res * self.s))
        gh = int(round(spec.height * spec.res * self.s))
        for mask, col, alpha in layers:
            if mask is None:
                continue
            m = (mask & inside)
            if not np.any(m):
                continue
            m_img = cv2.resize(np.flipud(m).astype(np.uint8), (gw, gh), interpolation=cv2.INTER_NEAREST)
            # clip into the canvas
            cu0, cv0 = max(u0, 0), max(v0, 0)
            cu1, cv1 = min(u0 + gw, self.W), min(v0 + gh, self.H_map)
            if cu1 <= cu0 or cv1 <= cv0:
                continue
            sub_m = m_img[cv0 - v0:cv1 - v0, cu0 - u0:cu1 - u0].astype(bool)
            roi = img[cv0:cv1, cu0:cu1]
            blended = (roi.astype(np.float32) * (1 - alpha) +
                       np.array(col, np.float32) * alpha).astype(np.uint8)
            roi[sub_m] = blended[sub_m]

    def draw_path(self, img, path, color=C_PATH):
        if path is None or len(path) < 2:
            return
        pts = self.w2p_arr(np.asarray(path)[:, :2])
        cv2.polylines(img, [pts], False, color, 2, cv2.LINE_AA)

    def draw_goal(self, img, goal, color=(0, 0, 255)):
        if goal is None:
            return
        u, v = self.w2p(goal[0], goal[1])
        cv2.drawMarker(img, (u, v), color, cv2.MARKER_TILTED_CROSS, 16, 2)
        if len(goal) > 2 and goal[2] is not None:
            e = self.w2p(goal[0] + 0.3 * math.cos(goal[2]), goal[1] + 0.3 * math.sin(goal[2]))
            cv2.arrowedLine(img, (u, v), e, color, 2, tipLength=0.3)

    def draw_robot(self, img, pose, cov=None, color=C_ROBOT, fov=True, localized=True):
        if pose is None:
            return
        fp = self.cfg.robot.footprint_world(pose)
        pts = self.w2p_arr(fp)
        col = color if localized else (0, 140, 255)
        cv2.polylines(img, [pts], True, col, 2, cv2.LINE_AA)
        x, y, t = pose
        c = self.w2p(x, y)
        e = self.w2p(x + 0.45 * math.cos(t), y + 0.45 * math.sin(t))
        cv2.arrowedLine(img, c, e, col, 2, tipLength=0.25)
        cv2.circle(img, c, 3, col, -1)
        if fov:
            cam = self.cfg.mount_xyz
            cx = x + cam[0] * math.cos(t) - cam[1] * math.sin(t)
            cy = y + cam[0] * math.sin(t) + cam[1] * math.cos(t)
            h = self.cfg.color_cam.hfov / 2.0
            rng = 1.2
            a0 = self.w2p(cx, cy)
            a1 = self.w2p(cx + rng * math.cos(t + h), cy + rng * math.sin(t + h))
            a2 = self.w2p(cx + rng * math.cos(t - h), cy + rng * math.sin(t - h))
            cv2.line(img, a0, a1, (220, 220, 220), 1, cv2.LINE_AA)
            cv2.line(img, a0, a2, (220, 220, 220), 1, cv2.LINE_AA)
        if cov is not None:
            P = np.asarray(cov)[:2, :2]
            try:
                w, V = np.linalg.eigh(P)
                w = np.sqrt(np.maximum(w, 1e-9)) * 2.0  # 2-sigma
                ang = math.degrees(math.atan2(V[1, 1], V[0, 1]))
                axes = (max(1, int(w[1] * self.s)), max(1, int(w[0] * self.s)))
                cv2.ellipse(img, c, axes, -ang, 0, 360, (0, 165, 255), 1, cv2.LINE_AA)
            except np.linalg.LinAlgError:
                pass

    def draw_sightlines(self, img, pose, marker_ids):
        if pose is None:
            return
        x, y, t = pose
        cam = self.cfg.mount_xyz
        cx = x + cam[0] * math.cos(t)
        cy = y + cam[0] * math.sin(t)
        for mid in marker_ids:
            mk = self.cfg.marker_by_id(mid)
            if mk is None:
                continue
            cv2.line(img, self.w2p(cx, cy), self.w2p(mk.center[0], mk.center[1]), (0, 255, 0), 1, cv2.LINE_AA)

    def draw_status(self, img, lines):
        y0 = self.H_map
        cv2.rectangle(img, (0, y0), (self.W, self.H), (20, 20, 20), -1)
        col_w = self.W // 2
        for i, line in enumerate(lines):
            col = i // 5
            row = i % 5
            cv2.putText(img, line, (12 + col * col_w, y0 + 22 + row * 21), cv2.FONT_HERSHEY_SIMPLEX,
                        0.52, C_TEXT, 1, cv2.LINE_AA)

    # ── analysis overlays (docs) ────────────────────────────────────────
    HEAT = {1: (0, 215, 255), 2: (90, 220, 140), 3: (60, 170, 60), 4: (30, 110, 30)}

    def draw_heatmap(self, img, xs, ys, H, max_n=4):
        res = xs[1] - xs[0] if len(xs) > 1 else 0.1
        over = img.copy()
        for j, y in enumerate(ys):
            for i, x in enumerate(xs):
                n = int(H[j, i])
                if n <= 0:
                    continue
                col = self.HEAT[min(n, max_n)]
                cv2.rectangle(over, self.w2p(x - res / 2, y + res / 2), self.w2p(x + res / 2, y - res / 2), col, -1)
        cv2.addWeighted(over, 0.65, img, 0.35, 0, img)

    def draw_legend_heat(self, img, max_n=4):
        y0 = self.H_map + 15
        cv2.putText(img, 'Markers detectable (best heading) from each spot:', (12, y0 + 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, C_TEXT, 1, cv2.LINE_AA)
        for n in range(1, max_n + 1):
            col = self.HEAT[n]
            x = 12 + (n - 1) * 90
            cv2.rectangle(img, (x, y0 + 25), (x + 30, y0 + 45), col, -1)
            cv2.putText(img, '%d%s' % (n, '+' if n == max_n else ''), (x + 36, y0 + 41),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, C_TEXT, 1, cv2.LINE_AA)
        cv2.putText(img, 'uncoloured = no fix possible (dead-reckoning only)', (12, y0 + 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, C_TEXT, 1, cv2.LINE_AA)
