#!/usr/bin/env python3
"""Ground-truth evaluator for Gazebo runs - MEASUREMENT ONLY.

Reads Gazebo's true robot pose (bridged /world/<w>/dynamic_pose/info -> /gt/poses) and the
obstacle layout of the test world (<world>.truth.json).  Nothing here is published to the
autonomy: it only listens to what the robot believes (/robot_pose, /localization/status,
/mission/state, /virtual_map) and scores it:
  * pose error between the virtual map pose and Gazebo (position + heading) over time
  * contacts with boulders / craters / walls, using the robot's real geometry from its meshes
  * minimum true clearance to boulders, completed excavate-and-dump cycles

  python3 gz_evaluator.py --truth world.truth.json --out run_dir --duration 600
"""
import argparse
import json
import math
import os
import signal
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

# robot outline in base_link (measured from the STL meshes, see README "Validation in Gazebo")
BODY = (-0.285, 0.517, 0.316)          # x_min, x_max, half width : chassis + wheels
BUCKET = (0.460, 0.722, 0.147)         # arm + bucket, worst-case reach over all bucket poses
WHEELS = [(0.417, 0.2733), (0.417, -0.2733), (-0.184, 0.2733), (-0.184, -0.2733)]
WHEEL_PATCH = (0.03, 0.0425)           # contact patch half length / half width


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def to_world(pose, x, y):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * x - s * y, pose[1] + s * x + c * y


def to_body(pose, x, y):
    dx, dy = x - pose[0], y - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def rect_point_dist(rect, px, py):
    x0, x1, hw = rect
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(-hw - py, 0.0, py - hw)
    return math.hypot(dx, dy)


class Evaluator(Node):
    def __init__(self, a):
        super().__init__('gz_evaluator')
        self.a = a
        self.truth_layout = json.load(open(a.truth))
        self.arena = self.truth_layout['arena']
        self.gt = []                 # (t, x, y, yaw)
        self.t = 0.0
        self.t0 = None
        self.est = None
        self.status = {}
        self.mstate = {}
        self.samples = []            # rows for the time series
        self.contacts = {}           # name -> [start, end]
        self.events = []
        self.min_clear = {}
        self.lost_time = 0.0
        self.last_sample_t = -1.0
        self.map_msg = None
        self.state_log = []
        self.max_cycle = 0
        self.done = False
        self.create_subscription(TFMessage, '/gt/poses', self.on_gt, 20)
        self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/robot_pose', self.on_est, 20)
        self.create_subscription(String, '/localization/status', self.on_status, 20)
        self.create_subscription(String, '/mission/state', self.on_state, 20)
        self.create_subscription(OccupancyGrid, '/virtual_map', self.on_map, 2)

    # ── inputs ────────────────────────────────────────────────────────
    def on_clock(self, m):
        self.t = m.clock.sec + m.clock.nanosec * 1e-9
        if self.t0 is None and self.t > 0:
            self.t0 = self.t
        if self.t0 is not None and self.t - self.t0 > self.a.duration:
            self.done = True

    def on_gt(self, m):
        for tf in m.transforms:
            if tf.child_frame_id == self.a.model:
                st = tf.header.stamp
                t = st.sec + st.nanosec * 1e-9 if (st.sec or st.nanosec) else self.t
                p = (t, tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation))
                if self.gt and t <= self.gt[-1][0]:
                    continue
                self.gt.append(p)
                if len(self.gt) > 4000:
                    self.gt = self.gt[-2000:]
                self.check_contacts(t, p[1:])

    def on_est(self, m):
        st = m.header.stamp
        self.est = (st.sec + st.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                    yaw_of(m.pose.pose.orientation))
        self.sample()

    def on_status(self, m):
        try:
            self.status = json.loads(m.data)
        except ValueError:
            pass

    def on_state(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        if s.get('state') != self.mstate.get('state'):
            self.state_log.append((round(self.t, 2), s.get('state'), s.get('status', '')))
        self.mstate = s
        self.max_cycle = max(self.max_cycle, int(s.get('cycle', 0)))

    def on_map(self, m):
        self.map_msg = m

    # ── truth helpers ─────────────────────────────────────────────────
    def gt_at(self, t):
        g = self.gt
        if not g or t < g[0][0] - 0.05 or t > g[-1][0] + 0.2:
            return None
        lo, hi = 0, len(g) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if g[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = g[lo], g[hi]
        if b[0] == a[0] or t <= a[0]:
            return a[1:]
        w = min(max((t - a[0]) / (b[0] - a[0]), 0.0), 1.0)
        return (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), wrap(a[3] + w * wrap(b[3] - a[3])))

    def clearance_boulder(self, pose, bx, by, r):
        px, py = to_body(pose, bx, by)
        return min(rect_point_dist(BODY, px, py), rect_point_dist(BUCKET, px, py)) - r

    def check_contacts(self, t, pose):
        touching = set()
        for k, (bx, by, r, h) in enumerate(self.truth_layout['boulders']):
            if math.hypot(bx - pose[0], by - pose[1]) > 1.6:
                continue
            c = self.clearance_boulder(pose, bx, by, r)
            key = 'boulder@(%.2f,%.2f)' % (bx, by)
            self.min_clear[key] = min(self.min_clear.get(key, 9.0), c)
            if c < 0.0:
                touching.add(key)
        for cx, cy, s in self.truth_layout['craters']:
            if math.hypot(cx - pose[0], cy - pose[1]) > 1.6:
                continue
            half = s / 2.0 - 0.02          # a wheel must be 2 cm past the rim to drop in
            for wx, wy in WHEELS:
                gx, gy = to_world(pose, wx, wy)
                # wheel patch centre inside the (shrunk) pit, patch half-size added
                if abs(gx - cx) < half + WHEEL_PATCH[0] * 0.5 and abs(gy - cy) < half + WHEEL_PATCH[1] * 0.5:
                    touching.add('crater@(%.2f,%.2f)' % (cx, cy))
        a = self.arena
        for lx, ly in [(BODY[0], BODY[2]), (BODY[0], -BODY[2]), (BODY[1], BODY[2]), (BODY[1], -BODY[2]),
                       (BUCKET[1], BUCKET[2]), (BUCKET[1], -BUCKET[2])]:
            gx, gy = to_world(pose, lx, ly)
            if not (a['x_min'] < gx < a['x_max'] and a['y_min'] < gy < a['y_max']):
                touching.add('wall')
        for key in touching:
            c = self.contacts.get(key)
            if c is None or t - c[-1][1] > 1.0:
                self.contacts.setdefault(key, []).append([t, t])
                self.events.append(dict(t=round(t, 2), contact=key, true_pose=[round(v, 3) for v in pose],
                                        est_pose=[round(v, 3) for v in self.est[1:]] if self.est else None,
                                        state=self.mstate.get('state'), status=self.mstate.get('status')))
                self.get_logger().warn('CONTACT %s at t=%.1f state=%s' % (key, t, self.mstate.get('state')))
            else:
                c[-1][1] = t

    def sample(self):
        if self.est is None or self.est[0] - self.last_sample_t < 0.2:
            return
        g = self.gt_at(self.est[0])
        if g is None:
            return
        self.last_sample_t = self.est[0]
        e = self.est
        st = self.status
        self.samples.append(dict(
            t=round(e[0], 2), gx=round(g[0], 4), gy=round(g[1], 4), gyaw=round(g[2], 4),
            ex=round(e[1], 4), ey=round(e[2], 4), eyaw=round(e[3], 4),
            err=round(math.hypot(e[1] - g[0], e[2] - g[1]), 4), err_yaw_deg=round(math.degrees(wrap(e[3] - g[2])), 3),
            sigma=round(float(st.get('sigma_xy', 99.0)), 4), fix_age=st.get('last_fix_age'),
            visible=len(st.get('visible', [])), state=self.mstate.get('state'), cycle=self.mstate.get('cycle', 0),
            res=st.get('last_result'), nfix=st.get('n_fixes'), nrel=st.get('n_relocks'), fsig=st.get('last_fix_sigma'),
            gb=st.get('gyro_bias'),
            stops=self.mstate.get('safety_stops'),
            v=self.mstate.get('v'), w=self.mstate.get('w')))

    # ── summary ───────────────────────────────────────────────────────
    def map_score(self):
        m = self.map_msg
        if m is None:
            return {}
        import numpy as np
        d = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        jj, ii = np.nonzero(d >= 50)
        xs = m.info.origin.position.x + (ii + 0.5) * m.info.resolution
        ys = m.info.origin.position.y + (jj + 0.5) * m.info.resolution
        dist = np.full(len(xs), 9.0)
        for bx, by, r, h in self.truth_layout['boulders']:
            dist = np.minimum(dist, np.abs(np.hypot(xs - bx, ys - by) - r))
        for cx, cy, s in self.truth_layout['craters']:
            dx = np.maximum(np.abs(xs - cx) - s / 2, 0)
            dy = np.maximum(np.abs(ys - cy) - s / 2, 0)
            outside = np.hypot(dx, dy)
            dist = np.minimum(dist, outside)
        n = len(xs)
        return dict(occupied_cells=int(n), within_10cm_of_true_obstacle=float((dist < 0.10).mean()) if n else None,
                    within_20cm=float((dist < 0.20).mean()) if n else None)

    def summary(self):
        import statistics
        # every sample after the first lock (the robot believed this pose, whatever the state)
        errs = [s['err'] for s in self.samples if s['state'] not in ('WAIT', None)]
        yerr = [abs(s['err_yaw_deg']) for s in self.samples if s['state'] not in ('WAIT', None)]
        per_cycle = {}
        for s in self.samples:
            per_cycle.setdefault(s['cycle'], []).append(s['err'])
        n_contacts = {k: len(v) for k, v in self.contacts.items()}
        obstacle_contacts = sum(v for k, v in n_contacts.items() if k != 'wall')
        out = dict(
            sim_duration=round(self.t - (self.t0 or self.t), 1),
            cycles_completed=self.max_cycle,
            final_state=self.mstate.get('state'),
            contacts_total=sum(n_contacts.values()), obstacle_contacts=obstacle_contacts,
            contacts=n_contacts, contact_events=self.events,
            min_true_clearance_to_boulders=round(min(self.min_clear.values()), 3) if self.min_clear else None,
            pose_err_mean=round(statistics.mean(errs), 4) if errs else None,
            pose_err_p95=round(sorted(errs)[int(0.95 * (len(errs) - 1))], 4) if errs else None,
            pose_err_max=round(max(errs), 4) if errs else None,
            yaw_err_mean_deg=round(statistics.mean(yerr), 2) if yerr else None,
            yaw_err_max_deg=round(max(yerr), 2) if yerr else None,
            pose_err_by_cycle={str(k): dict(mean=round(statistics.mean(v), 4), max=round(max(v), 4))
                               for k, v in sorted(per_cycle.items())},
            map=self.map_score(),
            state_log=self.state_log[-200:],
        )
        return out

    def write(self):
        os.makedirs(self.a.out, exist_ok=True)
        s = self.summary()

        def dump(obj, name, **kw):          # atomic: readers never see a half-written file
            path = os.path.join(self.a.out, name)
            with open(path + '.tmp', 'w') as f:
                json.dump(obj, f, **kw)
            os.replace(path + '.tmp', path)
        dump(s, 'summary.json', indent=1)
        dump(self.samples, 'series.json')
        if self.map_msg is not None:
            m = self.map_msg
            dump(dict(w=m.info.width, h=m.info.height, res=m.info.resolution, ox=m.info.origin.position.x,
                      oy=m.info.origin.position.y, data=list(m.data)), 'map.json')
        self.get_logger().info('summary: cycles %s contacts %s pose err mean %s max %s' % (
            s['cycles_completed'], s['contacts'], s['pose_err_mean'], s['pose_err_max']))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--truth', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=600.0)
    ap.add_argument('--model', default='rover_cat')
    a, _ = ap.parse_known_args()
    rclpy.init(args=sys.argv)
    node = Evaluator(a)
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True))
    k = 0
    while rclpy.ok() and not node.done and not stop['v']:
        rclpy.spin_once(node, timeout_sec=0.1)
        k += 1
        if k % 300 == 0:
            node.write()
    node.write()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
