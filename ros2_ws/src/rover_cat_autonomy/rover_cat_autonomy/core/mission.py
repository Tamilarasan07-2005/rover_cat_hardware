"""Excavate -> carry -> dump -> repeat, as a ROS-free state machine.

States
  WAIT      waiting for /mission/start (when autostart is off)
  INIT      start zone: find markers and lock the pose (turn in place if needed)
  SURVEY    drive to the back of the start zone, face the obstacle field, look
  TO_DIG    plan + drive to a pre-dig pose inside the excavation zone
  DIG       bucket down, push in, curl, lift, back out
  TO_DUMP   plan + drive to the pre-dump pose north of the berm, camera aimed
            at the start-zone markers
  RELOC     stand still until a fresh marker fix corrects the drift
  DUMP      face the berm, drive in, raise, tip, back out
  DONE / STOPPED
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from .arena import ArenaConfig, RobotModel, marker_visibility
from .controller import PurePursuit, clamp, rotate_to
from .costmap import CostMap, GridSpec, OccupancyGrid
from .geometry import T_from_se2, se2_between, se2_compose, wrap_angle
from .planner import astar, path_blocked, path_length, plan_with_footprint

DEFAULTS = dict(
    autostart=True,
    init_search=True,          # False = hold still, operator teleops in the start zone to lock
    init_best_view=True,       # after the first lock, turn to the heading that sees most markers
    init_survey=True,          # then look at the obstacle field from the back of the start zone
    max_cycles=0,              # 0 = keep going until stopped
    v_max=0.30, w_max=0.60, search_w=0.35,
    lookahead=0.40, goal_tol=0.10,
    obstacle_lethal=0.45, wall_lethal=0.55, inflate=1.0, inflate_gain=6.0,
    replan_period=2.0, nav_timeout=150.0,
    min_sigma_slowdown=0.20,
    travel_lift=0.30, travel_tilt=0.40,
    dig_lower_lift=-0.05, dig_lower_tilt=-0.20, dig_curl_tilt=0.55, dig_raise_lift=0.30,
    dig_speed=0.08,
    dump_lift=0.60, dump_tilt=-0.55, dump_speed=0.10,
    reloc_hold=2.5, reloc_sweep_deg=25.0,
    # safety governor: the whole footprint, pushed forward along the current command for
    # safety_horizon seconds (pivoting about the real rotation centre), must keep this far from
    # every sensed obstacle cell / the geofence - else stop, back off and replan; slow down inside
    # safety_slow.  Motions that increase the clearance are always allowed (so it can back away).
    safety_stop=0.06, safety_slow=0.25, safety_horizon=0.8, safety_wall=0.03,
)


@dataclass
class Command:
    v: float = 0.0
    w: float = 0.0
    lift: float = 0.30
    tilt: float = 0.40


@dataclass
class Inputs:
    t: float
    pose: Optional[tuple]          # EKF pose in map (None until initialised)
    localized: bool
    sigma_xy: float
    dr_pose: tuple                 # dead-reckoning pose (odom-like, always valid)
    visible_ids: List[int] = field(default_factory=list)
    last_fix_t: Optional[float] = None


class Sequence:
    """Runs a list of timed bucket / drive / rotate steps."""

    def __init__(self, steps, label):
        self.steps = steps
        self.label = label
        self.k = -1
        self.t0 = None
        self.dr0 = None
        self.aborted = False

    def step(self, m, inp: Inputs, cmd: Command):
        if self.aborted:
            cmd.v = cmd.w = 0.0
            return True
        if self.k < 0 or self._done_step(m, inp, cmd):
            self.k += 1
            self.t0, self.dr0 = inp.t, inp.dr_pose
            if self.k >= len(self.steps):
                return True
            s = self.steps[self.k]
            m.status = '%s: %s' % (self.label, s.get('name', s['type']))
            if s['type'] == 'bucket':
                cmd.lift = s.get('lift', cmd.lift)
                cmd.tilt = s.get('tilt', cmd.tilt)
        cmd.v, cmd.w = 0.0, 0.0
        s = self.steps[self.k]
        if s['type'] == 'drive':
            cmd.v = math.copysign(s['speed'], s['dist'])
            # hold the heading we had when the step started (gyro-based DR)
            e = wrap_angle(self.dr0[2] - inp.dr_pose[2])
            cmd.w = clamp(1.5 * e, -0.3, 0.3)
            if inp.pose is not None and m._governor_blocks(inp, cmd.v, cmd.w):
                m.log('[mission] safety: %s step stopped short - obstacle too close' % s.get('name', 'drive'))
                s['blocked'] = True
                cmd.v = cmd.w = 0.0
        elif s['type'] == 'rotate':
            yaw = inp.pose[2] if inp.pose is not None else inp.dr_pose[2]
            if 'dir' not in s:
                # turn the way that keeps the swinging rear / bucket clear (pivot = front axle)
                d = m._turn_direction(inp.pose, s['yaw']) if inp.pose is not None else None
                s['dir'] = d if d is not None else math.copysign(1.0, wrap_angle(s['yaw'] - yaw))
            cmd.w, done = m._rotate_dir(yaw, s['yaw'], s['dir'], m.p['w_max'])
            if not done and inp.pose is not None and m._governor_blocks(inp, 0.0, cmd.w):
                if not s.get('flipped') and m._turn_is_safe(inp.pose, s['yaw'], sweep=m._sweep_dir(yaw, s['yaw'], -s['dir'])):
                    s['dir'], s['flipped'] = -s['dir'], True
                else:
                    m.log('[mission] safety: no room for "%s" - abandoning %s here' % (s.get('name', 'turn'), self.label))
                    self.aborted = True
                cmd.w = 0.0
        return False

    def _done_step(self, m, inp, cmd):
        s = self.steps[self.k]
        el = inp.t - self.t0
        if s['type'] in ('bucket', 'wait'):
            return el >= s.get('wait', s.get('time', 0.0))
        if s['type'] == 'drive':
            if s.get('blocked'):
                return True
            d = se2_between(self.dr0, inp.dr_pose)[0]
            return abs(d) >= abs(s['dist']) - 0.01 or el > s.get('timeout', abs(s['dist']) / s['speed'] * 3 + 3)
        if s['type'] == 'rotate':
            yaw = inp.pose[2] if inp.pose is not None else inp.dr_pose[2]
            return abs(wrap_angle(s['yaw'] - yaw)) < math.radians(3.0) or el > 20.0
        return True


class Mission:
    def __init__(self, cfg: ArenaConfig, params=None, log=print):
        self.cfg = cfg
        self.p = dict(DEFAULTS)
        if params:
            self.p.update({k: v for k, v in params.items() if k in DEFAULTS})
        self.log = log
        self.spec = GridSpec.from_arena(cfg.arena, 0.05)
        self.grid = OccupancyGrid(self.spec, cfg.arena)
        self.cm = CostMap(self.spec, self.p['obstacle_lethal'], self.p['wall_lethal'],
                          self.p['inflate'], self.p['inflate_gain']).build(self.grid.occupied(), self.grid.outside)
        self.cm_version = 0
        self._occ = self.grid.occupied()
        self._seen = None
        # track the path with the rotation centre (the point that does not slide sideways), see PurePursuit
        self.pp = PurePursuit(lookahead=self.p['lookahead'], v_max=self.p['v_max'], w_max=self.p['w_max'],
                              goal_tol=self.p['goal_tol'], ref_x=cfg.robot.rotation_center_x,
                              ref_y=cfg.robot.rotation_center_y)
        self.cmd = Command(lift=self.p['travel_lift'], tilt=self.p['travel_tilt'])
        self.state = 'INIT' if self.p['autostart'] else 'WAIT'
        self.state_t = None
        self.status = ''
        self.cycle = 0
        self.nav = None
        self.seq = None
        self.goal = None
        self.m = cfg.mission
        self.dig_uses = {float(y): 0 for y in self.m['dig_y_candidates']}
        self.dump_idx = 0
        self._init = None
        self._reloc = None
        self.events = []
        self._fp = self._perimeter(cfg.robot)     # footprint outline, every 5 cm
        self.safety_stops = 0
        self.safety_info = ''

    # ── external control ────────────────────────────────────────────────
    def start(self):
        if self.state in ('WAIT', 'STOPPED', 'DONE'):
            self._set('INIT', None)
            return True
        return False

    def stop(self):
        self._set('STOPPED', None)
        self.nav = None
        self.seq = None

    def set_occupancy(self, occupied_mask, version, seen_mask=None):
        if version == self.cm_version and seen_mask is None:
            return
        if seen_mask is not None:
            self._seen = seen_mask
        if version == self.cm_version:
            return
        self._occ = occupied_mask
        self.cm.build(occupied_mask, self.grid.outside)
        self.cm_version = version

    @property
    def path(self):
        return self.nav['path'] if self.nav else None

    # ── main tick ───────────────────────────────────────────────────────
    def update(self, inp: Inputs) -> Command:
        if self.state_t is None:
            self.state_t = inp.t
        c = self.cmd
        c.v = c.w = 0.0
        st = self.state
        if st in ('WAIT', 'STOPPED', 'DONE'):
            self.status = {'WAIT': 'waiting for /mission/start',
                           'STOPPED': 'stopped', 'DONE': 'all cycles done'}[st]
            return c
        if st == 'INIT':
            self._init_step(inp)
        elif st in ('TO_DIG', 'TO_DUMP', 'SURVEY'):
            self._nav_step(inp)
        elif st == 'LOOK':
            self.status = 'mapping the obstacle field before planning'
            if inp.t - self.state_t >= float(self.m.get('survey_look_s', 1.5)):
                self._go_dig(inp)
        elif st in ('DIG', 'DUMP'):
            if self.seq.step(self, inp, c):
                self._seq_done(inp)
        elif st == 'RELOC':
            self._reloc_step(inp)
        if st != 'INIT' or inp.localized:
            self._govern(inp, c)
        return c

    # ── safety governor ─────────────────────────────────────────────────
    @staticmethod
    def _perimeter(r, step=0.05):
        f, b, w = r.front, r.back, r.half_width
        pts = [(x, s * w) for x in np.arange(-b, f + 1e-6, step) for s in (-1, 1)]
        pts += [(x, y) for y in np.arange(-w, w + 1e-6, step) for x in (-b, f)]
        return np.array(pts)

    def _predict(self, pose, v, w, horizon, dt=0.1):
        """Poses along a constant (v, w) command; the chassis pivots about rotation_center_x."""
        rcx, rcy = self.cfg.robot.rotation_center_x, self.cfg.robot.rotation_center_y
        rc = se2_compose(pose, (rcx, rcy, 0.0))
        out = []
        for _ in range(max(1, int(round(horizon / dt)))):
            dth, ds = w * dt, v * dt
            if abs(dth) > 1e-6:
                r = ds / dth
                inc = (r * math.sin(dth), r * (1.0 - math.cos(dth)), dth)
            else:
                inc = (ds, 0.0, 0.0)
            rc = se2_compose(rc, inc)
            out.append(se2_compose(rc, (-rcx, -rcy, 0.0)))
        return out

    def _footprint_clearance(self, poses):
        """(obstacle, geofence) clearance of the footprint outline for each pose (m)."""
        P = np.asarray(poses, dtype=float).reshape(-1, 3)
        c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
        X = P[:, 0:1] + c * self._fp[:, 0] - s * self._fp[:, 1]
        Y = P[:, 1:2] + s * self._fp[:, 0] + c * self._fp[:, 1]
        sp = self.spec
        ii = np.floor((X - sp.origin_x) / sp.res).astype(np.int64)
        jj = np.floor((Y - sp.origin_y) / sp.res).astype(np.int64)
        ok = (ii >= 0) & (ii < sp.width) & (jj >= 0) & (jj < sp.height)
        ii, jj = np.clip(ii, 0, sp.width - 1), np.clip(jj, 0, sp.height - 1)
        half = 0.5 * sp.res              # distances are to cell centres; a cell is 5 cm wide
        do = np.where(ok, self.cm.dist_obs[jj, ii] - half, 0.0)
        dw = np.where(ok, self.cm.dist_wall[jj, ii] - half, 0.0)
        return do.min(axis=1), dw.min(axis=1)

    def _govern(self, inp, c):
        """Last check on every motion command: stop / slow down near sensed obstacles."""
        self.safety_info = ''
        if inp.pose is None or (abs(c.v) < 1e-6 and abs(c.w) < 1e-6):
            return 'ok'
        p = self.p
        do0, dw0 = self._footprint_clearance([inp.pose])
        do0, dw0 = float(do0[0]), float(dw0[0])
        do, dw = self._footprint_clearance(self._predict(inp.pose, c.v, c.w, p['safety_horizon']))
        mo, mw = float(do.min()), float(dw.min())
        if (mo < p['safety_stop'] and mo < do0 - 0.003) or (mw < p['safety_wall'] and mw < dw0 - 0.003):
            self.safety_info = 'stop: %.2f m to %s' % (min(mo, mw), 'an obstacle' if mo < p['safety_stop'] else 'the wall')
            c.v = c.w = 0.0
            self.safety_stops += 1
            return 'stop'
        if mo < p['safety_slow'] and mo < do0 - 0.005:       # closing in on something: slow down
            k = max(0.35, (mo - p['safety_stop']) / (p['safety_slow'] - p['safety_stop']))
            c.v *= k
            c.w *= k
            self.safety_info = 'slow x%.2f (%.2f m)' % (k, mo)
            return 'slow'
        return 'ok'

    def _room_to_turn(self, inp, want_yaw):
        """No room to turn on the spot here: a short straight or curved move (v, w) that brings the
        pivot point away from obstacles / walls and the heading towards want_yaw.  None if no move is
        allowed by the governor."""
        need = self.cfg.robot.swing_radius + 0.05
        best = None
        for v in (0.10, -0.10):
            for w in (0.0, 0.25, -0.25):
                if self._governor_blocks(inp, v, w):
                    continue
                q = self._predict(inp.pose, v, w, 1.5)[-1]
                rc = self._rc_of(*q)
                do, dw = self.cm.clearance(rc[0], rc[1])
                room = min(do - need, dw - need + 0.03)
                score = min(room, 0.10) + 0.05 * math.cos(wrap_angle(want_yaw - q[2]))
                if best is None or score > best[0]:
                    best = (score, (v, w))
        return best[1] if best else None

    def _escape_motion(self, inp):
        """The simple motion (straight back / forward, or on the spot either way) that opens the most
        clearance in the next second without the governor stopping it - None if there is none."""
        best = None
        for v, w in ((-0.10, 0.0), (0.10, 0.0), (0.0, 0.35), (0.0, -0.35)):
            if self._governor_blocks(inp, v, w):
                continue
            do, dw = self._footprint_clearance(self._predict(inp.pose, v, w, 1.0))
            score = min(float(do[-1]), float(dw[-1]) + 0.20)
            if best is None or score > best[0]:
                best = (score, (v, w))
        return best[1] if best else None

    def _governor_blocks(self, inp, v, w):
        """Would the governor stop this command?"""
        tmp = Command(v=v, w=w)
        saved = (self.safety_stops, self.safety_info)
        res = self._govern(inp, tmp)
        self.safety_stops, self.safety_info = saved
        return res == 'stop'

    def _set(self, state, inp, msg=''):
        self.state = state
        self.state_t = inp.t if inp is not None else None
        self.events.append((state, msg))
        self.log('[mission] -> %s %s' % (state, msg))

    # ── INIT: lock the pose in the start zone ───────────────────────────
    def _init_step(self, inp):
        c = self.cmd
        c.lift, c.tilt = self.p['travel_lift'], self.p['travel_tilt']
        if self._init is None:
            self._init = {'yaw0': inp.dr_pose[2], 'phase': 0, 'hold_t': None, 'seen_t': None}
        s = self._init
        if inp.localized and inp.pose is not None:
            if self.p['init_best_view'] and not s.get('best_done'):
                if 'best_yaw' not in s:
                    s['best_yaw'] = self._best_view_yaw(inp.pose)
                    s['best_hold'] = None
                    if s['best_yaw'] is not None:
                        self.log('[mission] locked - turning to the best marker view (%.0f deg)'
                                 % math.degrees(s['best_yaw']))
                if s['best_yaw'] is not None and s['best_hold'] is None:
                    w, done = rotate_to(inp.pose[2], s['best_yaw'], w_max=0.35)
                    if not done and self._governor_blocks(inp, 0.0, w):
                        s['best_yaw'] = None          # no room to swing round: keep the view we have
                    else:
                        c.w = w
                        self.status = 'turning to best marker view'
                        if done:
                            s['best_hold'] = inp.t
                        return
                if s['best_hold'] is not None and inp.t - s['best_hold'] < 1.5:
                    self.status = 'refining the pose lock'
                    return
                s['best_done'] = True
            self.status = 'localised at (%.2f, %.2f, %.0f deg)' % (inp.pose[0], inp.pose[1], math.degrees(inp.pose[2]))
            self._init = None
            if self.p['init_survey'] and 'survey_point' in self.m:
                self._go_survey(inp)
            else:
                self._go_dig(inp)
            return
        if inp.visible_ids:
            s['seen_t'] = inp.t
        recently_seen = s['seen_t'] is not None and inp.t - s['seen_t'] < 0.6
        if recently_seen:
            if s['hold_t'] is None:
                s['hold_t'] = inp.t
            if inp.t - s['hold_t'] < 4.0:
                self.status = 'markers %s in view - holding still to lock pose' % (inp.visible_ids,)
                return            # stand still while the filter collects consistent fixes
        else:
            s['hold_t'] = None
        if not self.p['init_search']:
            self.status = 'no fix yet - teleop inside the start zone until LOCALISED'
            return
        # search: CCW to +100 deg, back to 0, CW to -100 deg, then keep turning CW
        targets = [math.radians(100), 0.0, math.radians(-100)]
        if s['phase'] < len(targets):
            tgt = wrap_angle(s['yaw0'] + targets[s['phase']])
            w, done = rotate_to(inp.dr_pose[2], tgt, w_max=self.p['search_w'], w_min=0.15)
            if done:
                s['phase'] += 1
            c.w = w
        else:
            c.w = -self.p['search_w']
        self.status = 'searching for start-zone markers (phase %d)' % s['phase']

    def _visible_count(self, pose):
        T = T_from_se2(pose, self.cfg.robot.base_height) @ self.cfg.T_base_optical()
        n, size = 0, 0.0
        for mk in self.cfg.markers:
            ok, px, _, _ = marker_visibility(self.cfg, T, mk)
            if ok:
                n += 1
                size += px
        return n, size

    def _turn_is_safe(self, pose, target_yaw, margin=0.03, sweep=None):
        """Footprint stays inside the arena and off sensed obstacles while turning on the spot
        (about the real rotation centre).  sweep: signed angle to turn instead of the shortest way."""
        r = self.cfg.robot
        rc = se2_compose(pose, (r.rotation_center_x, r.rotation_center_y, 0.0))
        e = wrap_angle(target_yaw - pose[2]) if sweep is None else sweep
        n = max(2, int(abs(e) / math.radians(5.0)) + 1)
        qs = [se2_compose((rc[0], rc[1], pose[2] + e * k / n), (-r.rotation_center_x, -r.rotation_center_y, 0.0))
              for k in range(n + 1)]
        do, dw = self._footprint_clearance(qs)
        do0, dw0 = self._footprint_clearance([pose])
        # already closer than the margin at the start (e.g. start zone next to a wall): don't get closer
        need_o = min(self.p['safety_stop'], float(do0[0]) - 0.005)
        need_w = min(margin, float(dw0[0]) - 0.005)
        return bool(np.all(do[1:] >= need_o) and np.all(dw[1:] >= need_w))

    def _turn_direction(self, pose, target_yaw):
        """+1 / -1: a safe way to turn on the spot to target_yaw (shortest first), None if neither is."""
        e = wrap_angle(target_yaw - pose[2])
        if abs(e) < math.radians(3.0):
            return 1.0
        if self._turn_is_safe(pose, target_yaw, sweep=e):
            return math.copysign(1.0, e)
        long_way = e - math.copysign(2.0 * math.pi, e)
        if self._turn_is_safe(pose, target_yaw, sweep=long_way):
            return math.copysign(1.0, long_way)
        return None

    @staticmethod
    def _sweep_dir(yaw, target, direction):
        """Signed angle from yaw to target when turning in `direction`."""
        e = wrap_angle(target - yaw)
        if e * direction < 0:
            e += direction * 2.0 * math.pi
        return e

    @staticmethod
    def _rotate_dir(yaw, target, direction, w_max, tol=math.radians(3.0), w_min=0.12):
        """rotate_to, but always turning in `direction` (+1 CCW / -1 CW)."""
        e = wrap_angle(target - yaw)
        if abs(e) < tol:
            return 0.0, True
        if e * direction < 0:
            e += direction * 2.0 * math.pi
        w = clamp(1.6 * e, -w_max, w_max)
        if abs(w) < w_min:
            w = math.copysign(w_min, w)
        return w, False

    def _rc_of(self, x, y, yaw):
        """Pivot point (rotation centre) of the base_link pose (x, y, yaw)."""
        p = se2_compose((x, y, yaw), (self.cfg.robot.rotation_center_x, self.cfg.robot.rotation_center_y, 0.0))
        return (p[0], p[1])

    def _base_of(self, rc, yaw):
        """base_link pose with heading yaw whose pivot point is rc."""
        return se2_compose((rc[0], rc[1], yaw), (-self.cfg.robot.rotation_center_x, -self.cfg.robot.rotation_center_y, 0.0))

    def _turns_ok_at(self, rc, yaws):
        """Can the robot whose pivot point is at rc turn on the spot through `yaws` (in order)?"""
        for a, b in zip(yaws[:-1], yaws[1:]):
            if self._turn_direction(self._base_of(rc, a), b) is None:
                return False
        return True

    @staticmethod
    def _arrival_yaw(path):
        if not path or len(path) < 2:
            return None
        a = path[max(0, len(path) - 4)]
        b = path[-1]
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-3:
            return None
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def _best_view_yaw(self, pose):
        """Heading (turning on the spot) that sees the most start-zone markers."""
        rcx = self.cfg.robot.rotation_center_x
        rc = se2_compose(pose, (rcx, 0.0, 0.0))
        here = self._visible_count(pose)
        best = None
        for deg in range(-180, 180, 10):
            yaw = wrap_angle(pose[2] + math.radians(deg))
            q = se2_compose((rc[0], rc[1], yaw), (-rcx, 0.0, 0.0))
            n, size = self._visible_count(q)
            key = (n, size - abs(deg))
            if best is None or key > best[0]:
                best = (key, yaw)
        if best is None or best[0][0] <= max(here[0], 1) or not self._turn_is_safe(pose, best[1]):
            return None
        return best[1]

    # ── goal selection ──────────────────────────────────────────────────
    def _goal_clear(self, x, y, yaws=None):
        """Room to turn on the spot at a goal (we align / look around at every goal).

        Goals are where the PIVOT POINT (rotation centre, rotation_center_x ahead of base_link) stops:
        turning on the spot leaves that point in place, so base_link ends exactly on the wanted pose
        after the final turn (pivoting about the front axle moved it up to 0.8 m before).
        With `yaws` (arrival heading, then the headings we will turn through) the real sweep is
        checked; without them, only a coarse pre-check is done."""
        do, dw = self.cm.clearance(x, y)
        if do < self.p['obstacle_lethal'] + 0.05 or dw < self.p['wall_lethal']:
            return False
        if yaws is None:
            return True
        yaws = [y_ for y_ in yaws if y_ is not None]
        if yaws:
            # standing there with the arrival heading must already leave room (bucket / rear vs walls)
            do0, dw0 = self._footprint_clearance([self._base_of((x, y), yaws[0])])
            if do0[0] < self.p['safety_slow'] or dw0[0] < self.p['safety_wall'] + 0.07:
                return False
        return self._turns_ok_at((x, y), yaws)

    def _dig_stroke_clear(self, x, y):
        """The whole footprint (not just the centre line) stays clear while pushing into the sand."""
        yaw = math.radians(self.m.get('dig_yaw_deg', 0.0))
        poses = [(x + d * math.cos(yaw), y + d * math.sin(yaw), yaw)
                 for d in np.arange(0.0, self.m['dig_forward'] + 0.051, 0.05)]
        do, dw = self._footprint_clearance(poses)
        return bool(np.all(do >= 0.10) and np.all(dw >= 0.05))

    def _go_dig(self, inp):
        if self.p['max_cycles'] and self.cycle >= self.p['max_cycles']:
            self._set('DONE', inp)
            return
        best = None
        x = float(self.m['dig_x'])
        yaw = math.radians(self.m.get('dig_yaw_deg', 0.0))
        for y in sorted(self.dig_uses, key=lambda v: abs(v - inp.pose[1])):
            rc = self._rc_of(x, y, yaw)                   # base_link (x, y, yaw) <=> pivot point rc
            if self.cm.is_lethal(*rc) or not self._dig_stroke_clear(x, y) or not self._goal_clear(*rc):
                continue
            path, why, tight = self._plan(self._rc_of(*inp.pose), rc)
            if path is None or not self._goal_clear(rc[0], rc[1], [self._arrival_yaw(path), yaw]):
                continue
            score = path_length(path) + 0.7 * self.dig_uses[y] + (3.0 if tight else 0.0)
            if best is None or score < best[0]:
                best = (score, y, path, tight, rc)
        if best is None:
            self.status = 'no reachable dig spot yet - retrying'
            self.nav = None
            self.state = 'TO_DIG'
            self.goal = None
            return
        _, y, path, tight, rc = best
        self.dig_uses[y] += 1
        self._start_nav(inp, 'TO_DIG', rc, yaw, path, tight)

    def _go_survey(self, inp):
        sx, sy = [float(v) for v in self.m['survey_point']]
        syaw = math.radians(float(self.m.get('survey_yaw_deg', 0.0)))
        why = 'no candidate'
        # the robot usually arrives facing west and must then turn to face the field; pivoting about
        # the front axle needs ~0.8 m behind it, so slide the look-out point east until that fits
        for dx in (0.0, 0.3, 0.6, 0.8):
            rc = self._rc_of(sx + dx * math.cos(syaw), sy + dx * math.sin(syaw), syaw)
            path, why, tight = self._plan(self._rc_of(*inp.pose), rc)
            if path is None or not self._goal_clear(rc[0], rc[1], [self._arrival_yaw(path), syaw]):
                continue
            self._start_nav(inp, 'SURVEY', rc, syaw, path, tight)
            return
        self.log('[mission] survey point unreachable (%s) - planning from here' % why)
        self._go_dig(inp)

    def _go_dump(self, inp):
        cands = self.m['dump_x_candidates']
        tx, ty = self.m['reloc_look_target']
        dump_yaw = math.radians(self.m['dump_yaw_deg'])
        sweep = math.radians(self.p['reloc_sweep_deg'])
        plans = {}
        # pass 1: arrive, face the markers, the +-25 deg re-localisation sweep, then face the berm - all
        # on this spot without touching anything; pass 2: the same without the optional sweep
        for with_sweep in (True, False):
            for k in range(len(cands)):
                xd = float(cands[(self.dump_idx + k) % len(cands)])
                yd = float(self.m['pre_dump_y'])
                # base_link must end at (xd, yd) facing the berm: that fixes the pivot point, which
                # every turn on the spot there (face markers, sweep, face berm) leaves in place
                rc = self._rc_of(xd, yd, dump_yaw)
                if self.cm.is_lethal(*rc) or not self._goal_clear(*rc):
                    continue
                if xd not in plans:
                    plans[xd] = self._plan(self._rc_of(*inp.pose), rc)
                path, why, tight = plans[xd]
                if path is None:
                    continue
                look = math.atan2(ty - yd, tx - xd)
                yaws = [self._arrival_yaw(path), look] + ([look + sweep, look - sweep] if with_sweep else []) + [dump_yaw]
                if not self._goal_clear(rc[0], rc[1], yaws):
                    continue
                self.dump_idx = (self.dump_idx + k) % len(cands)
                self._start_nav(inp, 'TO_DUMP', rc, look, path, tight)
                return
        self.status = 'no reachable pre-dump pose yet - retrying'
        self.state = 'TO_DUMP'
        self.nav = None
        self.goal = None

    # ── navigation ──────────────────────────────────────────────────────
    def _plan(self, start_xy, goal_xy):
        """Plan a path for the PIVOT POINT (that is what the controller tracks); the footprint check
        therefore uses the body outline as seen from the pivot point (rotation_center_x shifted)."""
        r = self.cfg.robot
        body = RobotModel(front=r.front - r.rotation_center_x, back=r.back + r.rotation_center_x,
                          half_width=r.half_width, rotation_center_x=0.0, base_height=r.base_height)
        path, why, tight = plan_with_footprint(self.cm, self._occ, self.grid.outside, start_xy, goal_xy, body)
        return path, why, tight

    def _start_nav(self, inp, state, goal_xy, goal_yaw, path, tight=False):
        self.goal = (goal_xy[0], goal_xy[1], goal_yaw)
        self.nav = {'goal': goal_xy, 'yaw': goal_yaw, 'path': path, 'plan_t': inp.t,
                    'plan_ver': self.cm_version, 'goal_ver': self.cm_version, 'align': False, 'fails': 0,
                    't0': inp.t, 'tight': tight, 'backoff': None}
        self.pp.set_path(path)
        self._set(state, inp, 'goal (%.2f, %.2f) path %.1f m' % (goal_xy[0], goal_xy[1], path_length(path)))

    def _replan(self, inp):
        n = self.nav
        path, why, tight = self._plan(self._rc_of(*inp.pose), n['goal'])
        n['plan_t'], n['plan_ver'] = inp.t, self.cm_version
        n['tight'] = tight
        if path is None and n['fails'] >= 6:
            # stuck for a while: allow squeezing past obstacles with only the robot's own half width
            tight = CostMap(self.spec, self.cfg.robot.half_width + 0.03, self.p['wall_lethal'],
                            self.p['inflate'], self.p['inflate_gain']).build(self._occ, self.grid.outside)
            path, why2 = astar(tight, self._rc_of(*inp.pose), n['goal'])
            if path is not None:
                n['tight'] = True
                self.log('[mission] no normal path (%s) - using a tight path, driving slowly' % why)
        if path is None:
            n['fails'] += 1
            n['path'] = None
            self.pp.set_path(None)
            self.status = 'replan failed (%s) x%d' % (why, n['fails'])
            if n['fails'] in (1, 6, 20):
                self.log('[mission] planning failed: %s (attempt %d)' % (why, n['fails']))
            return False
        n['path'] = path
        n['fails'] = 0
        self.pp.set_path(path)
        return True

    def _unknown_ahead(self, pose, dist=1.4):
        """Fraction of the next `dist` metres of path the depth camera has not looked at yet."""
        if self._seen is None or not self.nav or not self.nav.get('path'):
            return 0.0
        path = self.nav['path']
        k0 = self.pp.progress_index()
        acc, n, unk = 0.0, 0, 0
        for k in range(k0 + 1, len(path)):
            acc += math.hypot(path[k][0] - path[k - 1][0], path[k][1] - path[k - 1][1])
            if acc > dist:
                break
            i, j = self.spec.world_to_cell(*path[k])
            if self.spec.in_bounds(i, j):
                n += 1
                unk += not self._seen[j, i]
        return unk / float(n) if n else 0.0

    def _blocked_ahead(self, pose):
        """Imminent contact: a sensed obstacle right at the front edge (bucket) or just ahead of it."""
        r = self.cfg.robot
        pts = [(r.front + d, 0.0) for d in (0.0, 0.08, 0.16)]
        pts += [(r.front + 0.04, lat) for lat in (-r.half_width, -r.half_width / 2, r.half_width / 2, r.half_width)]
        for fx, fy in pts:
            px, py, _ = se2_compose(pose, (fx, fy, 0.0))
            do, dw = self.cm.clearance(px, py)
            if do < 0.04 or dw < 0.02:
                return True
        return False

    def _nav_step(self, inp):
        c = self.cmd
        c.lift, c.tilt = self.p['travel_lift'], self.p['travel_tilt']
        if inp.pose is None:
            self.status = 'lost pose - holding'
            return
        if self.nav is None:                       # goal selection had failed: retry
            if inp.t - (self.state_t or inp.t) >= 1.0:
                self.state_t = inp.t
                (self._go_dump if self.state == 'TO_DUMP' else self._go_dig)(inp)
            return
        n = self.nav
        if inp.t - n['t0'] > self.p['nav_timeout']:
            self.log('[mission] navigation timeout - choosing a new goal')
            self.nav = None
            return
        if n['align']:
            if n.get('align_dir') is None:
                # the chassis pivots about its front axle: pick a turning direction that clears everything
                n['align_dir'] = self._turn_direction(inp.pose, n['yaw'])
                if n['align_dir'] is None:
                    self.log('[mission] no room to turn to %.0f deg at the goal - skipping the alignment'
                             % math.degrees(n['yaw']))
                    if self.state == 'TO_DIG':          # digging needs the heading: try another dig spot
                        self.nav = None
                        self._go_dig(inp)
                    else:
                        self._arrived(inp)
                    return
            w, done = self._rotate_dir(inp.pose[2], n['yaw'], n['align_dir'], self.p['w_max'])
            if not done and self._governor_blocks(inp, 0.0, w):
                # something the camera only saw on arrival is in the way: other way round, or give up the turn
                if not n.get('align_flipped') and self._turn_is_safe(
                        inp.pose, n['yaw'], sweep=self._sweep_dir(inp.pose[2], n['yaw'], -n['align_dir'])):
                    n['align_dir'], n['align_flipped'] = -n['align_dir'], True
                    return
                self.log('[mission] safety: cannot finish turning to %.0f deg here - skipping the alignment'
                         % math.degrees(n['yaw']))
                if self.state == 'TO_DIG':
                    self.nav = None
                    self._go_dig(inp)
                else:
                    self._arrived(inp)
                return
            c.w = w
            self.status = 'aligning to %.0f deg' % math.degrees(n['yaw'])
            if done:
                self._arrived(inp)
            return
        if self.cm_version != n.get('goal_ver'):
            n['goal_ver'] = self.cm_version
            gx, gy = n['goal']
            yaws = [self._arrival_yaw(n['path']), n['yaw']] if n.get('path') else None
            if yaws and self.state == 'TO_DUMP':
                yaws.append(math.radians(self.m['dump_yaw_deg']))
            if self.state != 'SURVEY' and not self._goal_clear(gx, gy, yaws):
                self.log('[mission] goal (%.2f, %.2f) now too close to an obstacle - choosing another' % (gx, gy))
                c.v = c.w = 0.0
                self.nav = None
                (self._go_dump if self.state == 'TO_DUMP' else self._go_dig)(inp)
                return
        need = n['path'] is None and inp.t - n['plan_t'] > 1.0
        need |= n['path'] is not None and not n.get('tight') and \
            path_blocked(self.cm, n['path'], self.pp.progress_index())
        need |= (self.cm_version != n['plan_ver'] and inp.t - n['plan_t'] > self.p['replan_period'])
        if need:
            self._replan(inp)
        if n['path'] is None:
            return
        scale = 1.0
        if inp.sigma_xy > self.p['min_sigma_slowdown']:
            scale = 0.6
        do, _ = self.cm.clearance(inp.pose[0], inp.pose[1])
        if do < 0.7:
            scale = min(scale, 0.6)
        if n.get('tight'):
            scale = min(scale, 0.4)
        if self._unknown_ahead(inp.pose) > 0.3:
            scale = min(scale, 0.45)          # creep into ground the camera has not mapped yet
        v, w, done = self.pp.compute(inp.pose, scale)
        rc_now = self._rc_of(*inp.pose)
        if math.hypot(rc_now[0] - n['goal'][0], rc_now[1] - n['goal'][1]) < self.p['goal_tol']:
            v, w, done = 0.0, 0.0, True       # pivot point on the goal: only the heading is left to fix
        # after turning on the spot towards a new heading, pause so the depth camera maps what is ahead
        dt = min(max(inp.t - n.get('last_t', inp.t), 0.0), 0.5)
        n['last_t'] = inp.t
        if v == 0.0 and w != 0.0:
            n['turned'] = n.get('turned', 0.0) + abs(w) * dt
        elif v > 0.0 and n.get('turned', 0.0) > math.radians(40):
            n['turned'] = 0.0
            n['look_until'] = inp.t + 0.8
        if n.get('look_until') and inp.t < n['look_until']:
            c.v = c.w = 0.0
            self.status = 'looking ahead before driving'
            return
        if v == 0.0 and w != 0.0 and not done:
            # pure pursuit wants to turn on the spot. The chassis pivots about its front axle, so the rear
            # swings ~0.79 m: pick a direction in which the WHOLE turn to the wanted heading is clear and
            # keep it until the turn is over (re-deciding on a partial view made it dither left/right).
            # If neither way is clear, drive straight to where there is room first.
            want = wrap_angle(inp.pose[2] + self.pp.last_alpha)
            d = n.get('spin_dir')
            if d is not None and not self._turn_is_safe(inp.pose, inp.pose[2], sweep=math.copysign(math.radians(20), d)):
                d = None
            if d is None and n.get('room') is None:
                d = self._turn_direction(inp.pose, want)
            n['spin_dir'] = d
            if d is not None:
                w = d * abs(w)
                n['room'] = None
            else:
                if n.get('room') is None or inp.t - n['room'][1] > 1.5:
                    n['room'] = (self._room_to_turn(inp, want), inp.t)
                mv = n['room'][0]
                if mv is not None and not self._governor_blocks(inp, *mv) and \
                        self._turn_direction(inp.pose, want) is None:
                    v, w = mv
                    self.status = 'moving %s to make room to turn' % ('forward' if mv[0] > 0 else 'back')
                else:
                    n['room'] = None
                    if self._turn_direction(inp.pose, want) is None:
                        v, w = 0.0, 0.0
                        n['fails'] += 1
                        self._replan(inp)
        elif v != 0.0:
            n['spin_dir'] = None
            n['room'] = None
        if n.get('backoff') is not None:
            # moving away from something we nearly touched (straight back / forward / turning on the
            # spot, whichever opens the most room), then replan
            bv, bw = n.get('escape', (-0.10, 0.0))
            moved = abs(se2_between(n['backoff'], inp.dr_pose)[0]) + 0.4 * abs(wrap_angle(inp.dr_pose[2] - n['backoff'][2]))
            if moved < 0.20 and inp.t - n['backoff_t'] < 4.0 and not self._governor_blocks(inp, bv, bw):
                c.v, c.w = bv, bw
                self.status = 'backing off from an obstacle'
                return
            n['backoff'] = None
            self._replan(inp)
            return
        if (v != 0.0 or w != 0.0) and self._governor_blocks(inp, v, w):
            # SAFETY: the footprint would come within safety_stop of a mapped obstacle / the geofence
            # along this command - stop, move to where there is more room, and plan again from there
            n['safety_stops'] = n.get('safety_stops', 0) + 1
            esc = self._escape_motion(inp)
            if esc is not None:
                n['backoff'], n['backoff_t'], n['escape'] = inp.dr_pose, inp.t, esc
            self._govern(inp, Command(v=v, w=w))
            self.log('[mission] safety stop (%s) - %s and replanning' % (
                self.safety_info, 'moving clear (v %.2f w %.2f)' % esc if esc else 'no clear way out'))
            if n['safety_stops'] >= 4:
                self.log('[mission] repeated safety stops - choosing a new goal')
                self.nav = None
            else:
                self._replan(inp)
            c.v = c.w = 0.0
            self.status = 'safety stop - replanning'
            return
        if v > 0 and self._blocked_ahead(inp.pose):
            back = se2_compose(inp.pose, (-self.cfg.robot.back - 0.2, 0.0, 0.0))
            if self.cm.clearance(back[0], back[1])[0] > 0.15 and self.cm.clearance(back[0], back[1])[1] > 0.1:
                n['backoff'], n['backoff_t'], n['escape'] = inp.dr_pose, inp.t, (-0.10, 0.0)
                self.log('[mission] obstacle right at the bucket - backing off and replanning')
            v, w = 0.0, 0.0
            self.status = 'obstacle ahead - replanning'
        else:
            self.status = '%s: %.1f m to go' % (self.state, path_length(n['path'][self.pp.progress_index():]))
        c.v, c.w = v, w
        if done:
            if n['yaw'] is not None:
                n['align'] = True
            else:
                self._arrived(inp)

    def _arrived(self, inp):
        if self.state == 'SURVEY':
            self.nav = None
            self._set('LOOK', inp)
        elif self.state == 'TO_DIG':
            self._start_dig(inp)
        elif self.state == 'TO_DUMP':
            self._reloc = {'t0': inp.t, 'sweep': 0, 'center': self.nav['yaw'], 'target': None}
            self._set('RELOC', inp, 'looking at markers %s' % (self.m['reloc_look_target'],))

    # ── re-localisation in front of the start zone ──────────────────────
    def _reloc_step(self, inp):
        r = self._reloc
        fresh = inp.last_fix_t is not None and inp.last_fix_t > r['t0'] + 0.3
        if fresh and inp.localized:
            self.log('[mission] re-localised before dumping (sigma %.3f m)' % inp.sigma_xy)
            self._start_dump(inp)
            return
        if r['target'] is not None:
            w, done = self._rotate_dir(inp.pose[2], r['target'], r['dir'], 0.4)
            if not done and self._governor_blocks(inp, 0.0, w):
                done = True                         # no room for this sweep: wait for a fix from here
            self.cmd.w = w if not done else 0.0
            if done:
                r['target'] = None
                r['t0'] = inp.t
            return
        if inp.t - r['t0'] < self.p['reloc_hold']:
            self.status = 'RELOC: waiting for marker fix'
            return
        sweeps = [1, -1]
        while r['sweep'] < len(sweeps):
            tgt = wrap_angle(r['center'] + sweeps[r['sweep']] * math.radians(self.p['reloc_sweep_deg']))
            r['sweep'] += 1
            d = self._turn_direction(inp.pose, tgt)
            if d is not None:                      # only sweep where the rear has room to swing
                r['target'], r['dir'] = tgt, d
                return
        self.log('[mission] no marker fix at the pre-dump pose - dumping on dead reckoning')
        self._start_dump(inp)

    # ── bucket sequences ────────────────────────────────────────────────
    def _start_dig(self, inp):
        p = self.p
        steps = [
            {'type': 'bucket', 'name': 'lower bucket', 'lift': p['dig_lower_lift'], 'tilt': p['dig_lower_tilt'], 'wait': 1.5},
            {'type': 'drive', 'name': 'push into sand', 'dist': self.m['dig_forward'], 'speed': p['dig_speed']},
            {'type': 'bucket', 'name': 'curl bucket', 'tilt': p['dig_curl_tilt'], 'wait': 1.2},
            {'type': 'bucket', 'name': 'lift load', 'lift': p['dig_raise_lift'], 'wait': 1.5},
            {'type': 'drive', 'name': 'back out', 'dist': -self.m['dig_forward'], 'speed': 0.12},
        ]
        self.seq = Sequence(steps, 'DIG')
        self.nav = None
        self._set('DIG', inp)

    def _start_dump(self, inp):
        p = self.p
        d = abs(self.m['pre_dump_y'] - self.m['dump_y'])
        steps = [
            {'type': 'rotate', 'name': 'face the berm', 'yaw': math.radians(self.m['dump_yaw_deg'])},
            {'type': 'drive', 'name': 'drive to berm', 'dist': d, 'speed': p['dump_speed']},
            {'type': 'bucket', 'name': 'raise bucket', 'lift': p['dump_lift'], 'wait': 1.5},
            {'type': 'bucket', 'name': 'tip sand', 'tilt': p['dump_tilt'], 'wait': 2.0},
            {'type': 'bucket', 'name': 'un-tip', 'tilt': 0.0, 'wait': 1.0},
            {'type': 'drive', 'name': 'back away', 'dist': -d, 'speed': 0.12},
            {'type': 'bucket', 'name': 'travel pose', 'lift': p['travel_lift'], 'tilt': p['travel_tilt'], 'wait': 0.8},
        ]
        self.seq = Sequence(steps, 'DUMP')
        self.nav = None
        self._reloc = None
        self._set('DUMP', inp)

    def _seq_done(self, inp):
        if self.seq is not None and self.seq.aborted:
            self.seq = None
            if self.state == 'DUMP':                # could not face the berm from there: try the next spot
                self.dump_idx += 1
                self._go_dump(inp)
            else:
                self._go_dump(inp)
            return
        if self.state == 'DIG':
            self.seq = None
            self._go_dump(inp)
        elif self.state == 'DUMP':
            self.seq = None
            self.cycle += 1
            self.dump_idx += 1
            self.log('[mission] cycle %d complete' % self.cycle)
            self._go_dig(inp)
