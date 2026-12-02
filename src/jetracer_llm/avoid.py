"""Obstacle avoidance for the Speed Track: LiDAR obstacles + camera road in one local map.

numpy + OpenCV, Python 2.7 / 3. Vehicle frame: x forward, y RIGHT, origin at the rear axle.
No obstacle size is assumed. While an obstacle is on the road ahead, every frame:
  1. the road mask of lane.py is projected to the ground (needs a rough camera model)
  2. LiDAR returns are put into the same grid
  3. two-segment steering paths are checked with the car's body against both
     (free_LiDAR AND free_camera); the best one gives the steering
  4. no path long enough -> stop
Without an obstacle the plain lane follower keeps control. No usable LiDAR -> slow down
only; but if it is lost while an obstacle is being passed -> stop until it is back.
"""
from __future__ import division
import math
import cv2
import numpy as np
from . import verifier as V

DEFAULTS = dict(
    road_w=0.45,        # m, MEASURE (used by fit_camera only)
    car_w=0.20,         # m, MEASURE
    front=0.25,         # m, rear axle -> front bumper, MEASURE
    rear=0.06,          # m, rear axle -> rear bumper, MEASURE
    wheelbase=0.17,     # m, MEASURE
    steer_max_deg=30.0, # road-wheel angle at steer = 1, MEASURE
    v_full=0.8,         # m/s at throttle fraction 1 of THIS run (0 = no motion compensation), MEASURE
    lidar_x=0.10,       # m, rear axle -> LiDAR, MEASURE
    lidar_yaw_deg=0.0,  # angle added to every beam; 180 if angle 0 looks backwards, MEASURE
    lidar_flip=False,   # True if angles grow clockwise (LiDAR upside down)
    cam_h=0.12,         # m, lens height, MEASURE
    cam_x=0.15,         # m, rear axle -> lens, MEASURE
    cam_pitch_deg=20.0, # down; from fit_camera
    cam_hfov_deg=160.0, # over the full image width; from fit_camera
    latency=0.20,       # s, command -> wheels (software + servo), MEASURE
    w_lane=0.10, w_keep=0.50,   # cost of leaving the lane steering / of changing the plan
    max_age=0.55,       # s (a 5.5 Hz scan is up to ~0.42 s old just before the next one); older scan = LiDAR unusable
    min_valid=0.10,     # minimum share of finite returns in a usable scan
    look=0.90,          # m ahead of the bumper in which an obstacle activates the planner
    clear=0.03,         # m, hard clearance to LiDAR returns (beyond the body circles)
    soft=0.10,          # m, preferred extra clearance
    edge_over=0.04,     # m, how far the body may reach over the road edge
    seg=0.28, reach=0.80,   # m, first path segment and total path length
    min_points=2,
    confirm=2,          # an obstacle beyond `instant` must be seen in this many consecutive scans at about the
                        # same place before the car swerves (bumpy floor / car pitching = LiDAR hits the floor once)
    confirm_d=0.12,     # m, "same place" between two scans
    instant=0.25,       # m ahead of the bumper: closer returns act at once (no confirmation); the verifier
                        # gate brakes for every return in the corridor anyway, confirmed or not
    hold=0.5,           # s, stay in planner mode after the obstacle disappears
    slow=0.6,           # throttle factor in planner mode
    no_lidar=0.6,       # throttle factor without usable LiDAR
    stop_len=0.16,      # m, stop if the best path is free for less than this
    gate=True,          # LiDAR side of the verifier as an independent last check
    brake_decel=1.5,    # m/s^2, MEASURE with tools/measure_braking.py (gate only)
    gate_margin=0.06, gate_side=0.02)   # m, margins ahead / beside the car (gate only)

RES, X0, X1, Y1 = 0.02, -0.20, 1.40, 0.90          # grid: x in [X0, X1), y in [-Y1, Y1)
NX, NY = int(round((X1 - X0) / RES)), int(round(2 * Y1 / RES))
BORDER_PX = 6.0      # the road mask ends this much inside the true border (line + filters), both sides together


def params(**kw):
    bad = set(kw) - set(DEFAULTS)
    if bad:
        raise ValueError('unknown avoid parameter(s): %s' % ', '.join(sorted(bad)))
    p = dict(DEFAULTS)
    p.update(kw)
    return p


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max, p):
    """(points Nx2 in the vehicle frame, share of valid beams)."""
    r = np.asarray(ranges, dtype=np.float64)
    if r.size == 0:
        return np.zeros((0, 2)), 0.0
    with np.errstate(invalid='ignore'):
        ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    a = angle_min + np.arange(r.size) * angle_inc
    if p['lidar_flip']:
        a = -a
    a = a[ok] + math.radians(p['lidar_yaw_deg'])
    r = r[ok]
    return np.stack([p['lidar_x'] + r * np.cos(a), -r * np.sin(a)], 1), float(ok.mean())


def project(x, y, size, p, pitch=None, hfov=None):
    """ground points (vehicle frame) -> pixel coordinates (u, v) in an image of `size` (w, h).
    Equidistant lens, 1280x720 sensor image resized (possibly squeezed) to size."""
    f = 640.0 / math.radians((p['cam_hfov_deg'] if hfov is None else hfov) / 2.0)
    a = math.radians(p['cam_pitch_deg'] if pitch is None else pitch)
    fw, rt, dn = np.asarray(x) - p['cam_x'], np.asarray(y), p['cam_h']
    cz = fw * math.cos(a) + dn * math.sin(a)
    cy = dn * math.cos(a) - fw * math.sin(a)
    q = np.hypot(rt, cy)
    s = f * np.arctan2(q, cz) / np.maximum(q, 1e-9)
    return (rt * s + 640) * size[0] / 1280.0 - 0.5, (cy * s + 360) * size[1] / 720.0 - 0.5


def fit_camera(trace, size, p):
    """Pitch and field of view from ONE picture of a straight road of known width.
    trace: LaneFollower trace (both borders visible). Returns (pitch_deg, hfov_deg, rms_px) or None.
    The car must stand on a straight, roughly parallel to it."""
    rows = [(q[0], q[1], q[2] - 1) for q in trace if q[1] > 1 and q[2] < size[0] - 1]
    if len(rows) < 15:
        return None
    v = np.array([r[0] for r in rows], float)
    wd = np.array([r[2] - r[1] + 1 for r in rows], float) + BORDER_PX
    xs = np.concatenate([np.linspace(p['cam_x'] - 0.1, 0.6, 200), np.linspace(0.62, 4.0, 200)])
    best = None
    pr, hr = np.arange(0, 41, 1.0), np.arange(90, 181, 2.0)
    for _ in range(2):
        for pitch in pr:
            for hfov in hr:
                ul, vl = project(xs, -p['road_w'] / 2, size, p, pitch, hfov)
                ur, vr = project(xs, p['road_w'] / 2, size, p, pitch, hfov)
                o = np.argsort(vl)
                use = (v >= vl[o][0]) & (v <= vl[o][-1])
                if use.sum() < max(15, 0.6 * v.size):
                    continue
                e = (np.interp(v, vl[o], (ur - ul)[o]) - wd)[use]
                rms = float(np.sqrt(np.mean(e ** 2)))
                if best is None or rms < best[2]:
                    best = (float(pitch), float(hfov), rms)
        if best is None:
            return None
        pr, hr = best[0] + np.arange(-1, 1.01, 0.2), best[1] + np.arange(-2, 2.01, 0.4)
    return best


class Avoider(object):
    def __init__(self, **kw):
        self.p = p = params(**kw)
        gx = X0 + (np.arange(NX) + 0.5) * RES
        gy = -Y1 + (np.arange(NY) + 0.5) * RES
        self.gx, self.gy = np.meshgrid(gx, gy, indexing='ij')
        self.size = None
        kmax = math.tan(math.radians(p['steer_max_deg'])) / p['wheelbase']
        st = np.linspace(-1, 1, 15)
        s1, s2 = [g.ravel() for g in np.meshgrid(st, st, indexing='ij')]
        self.s1, self.s2, self.ds = s1, s2, 0.04
        n = int(round(p['reach'] / self.ds))
        k1 = np.tan(s1 * math.radians(p['steer_max_deg'])) / p['wheelbase']
        k2 = np.tan(s2 * math.radians(p['steer_max_deg'])) / p['wheelbase']
        assert abs(k1).max() <= kmax + 1e-9
        x, y, th = np.zeros(s1.size), np.zeros(s1.size), np.zeros(s1.size)
        # the body as circles along x, the last one reaching past the bumper
        self.body = tuple(np.linspace(0.0, max(0.06, p['front'] - 0.06), max(3, int(math.ceil((p['front'] - 0.06) / 0.10)) + 1)))
        self.radius = math.hypot(p['car_w'] / 2, 0.5 * (self.body[1] - self.body[0]))
        sx, sy = [], []
        for i in range(n):
            k = np.where((i + 0.5) * self.ds < p['seg'], k1, k2)
            th += 0.5 * k * self.ds
            x, y = x + self.ds * np.cos(th), y + self.ds * np.sin(th)
            th += 0.5 * k * self.ds
            sx.append([x + b * np.cos(th) for b in self.body])
            sy.append([y + b * np.sin(th) for b in self.body])
        sx, sy = np.array(sx), np.array(sy)                          # step, body, path
        self.ix = np.clip(((sx - X0) / RES).astype(int), 0, NX - 1)
        self.iy = np.clip(((sy + Y1) / RES).astype(int), 0, NY - 1)
        self.reset()

    def reset(self):
        self.t_obs, self.prev, self.gated = None, 0.0, False
        self.t_scan, self.t_seen, self.seen, self.n_seen, self.n_gate = None, None, np.zeros((0, 2)), 0, 0
        p = self.p
        self.ver = V.Verifier(V.make_params(dict(
            wheelbase=p['wheelbase'], width=p['car_w'], lateral_margin=p['gate_side'],
            brake_decel=p['brake_decel'], safety_margin=p['gate_margin'], front_offset=p['front'],
            rear_offset=p['rear'], react_time=p['latency']))) if p['gate'] else None

    def gate(self, scan, steer, frac):
        """Verifier, LiDAR side (Eq. 3/4 of the proposal): throttle fraction for which the corridor
        of (speed, steer) is free. Uses only the raw scan - not the camera, the road mask, the
        local map or the motion compensation - so an error in those cannot disable it."""
        p = self.p
        self.gated = False
        if self.ver is None or scan is None or scan[1] > p['max_age'] or frac <= 0:
            return frac
        x, y = scan[0][:, 0], scan[0][:, 1]
        own = (x > -p['rear']) & (x < p['front']) & (np.abs(y) < p['car_w'] / 2)
        near = scan[0][~own & (np.abs(x) < 3.0) & (np.abs(y) < 3.0)]
        self.ver.begin(True, True, [(a, -b) for a, b in near], [], data_age=scan[1])
        v = (p['v_full'] if p['v_full'] > 0 else 1.0) * frac
        s = self.ver.fastest_free((v, -steer * math.radians(p['steer_max_deg'])))
        self.gated = s <= 0.0
        return frac * s / v

    def _maps(self, size, roi_bottom):
        u, v = project(self.gx, self.gy, size, self.p)
        self.size = size
        self.known = (u >= 1) & (u < size[0] - 1) & (v >= 0) & (v < roi_bottom * size[1]) & \
            (self.gx > self.p['cam_x'] + 0.03)
        self.u, self.v = np.clip(np.round(u), 0, size[0] - 1).astype(int), np.clip(np.round(v), 0, size[1] - 1).astype(int)

    def _cell(self, x, y):
        i, j = ((np.asarray(x) - X0) / RES).astype(int), ((np.asarray(y) + Y1) / RES).astype(int)
        ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY)
        return i, j, ok

    def compensate(self, pts, age, steer, frac):
        """move old returns into the present vehicle frame using the commanded motion"""
        d = self.p['v_full'] * frac * age
        if d <= 0 or not len(pts):
            return pts
        k = math.tan(steer * math.radians(self.p['steer_max_deg'])) / self.p['wheelbase']
        th = k * d
        dx, dy = d * math.cos(th / 2), d * math.sin(th / 2)
        x, y = pts[:, 0] - dx, pts[:, 1] - dy
        return np.stack([x * math.cos(th) + y * math.sin(th), -x * math.sin(th) + y * math.cos(th)], 1)

    # ---------- decision ----------
    def update(self, scan, lane, t, frac=0.0):
        """scan: (points, age_s, valid_share) or None; lane: LaneFollower result (mask, steer, ...);
        frac: throttle fraction applied in the previous frame. steer=None -> use the lane steering."""
        p = self.p
        if scan is None or scan[1] > p['max_age'] or scan[2] < p['min_valid']:
            why = 'no scan' if scan is None else ('old scan' if scan[1] > p['max_age'] else 'few beams')
            if self.t_obs is not None:                     # an obstacle is close and we are blind now
                return self._out(self.prev, 0.0, True, 'lidar lost while avoiding: ' + why)
            return self._out(None, p['no_lidar'], False, 'lidar: ' + why)
        # returns from the car itself move with the car: drop them BEFORE motion compensation
        x, y = scan[0][:, 0], scan[0][:, 1]
        own = (x > -p['rear']) & (x < p['front']) & (np.abs(y) < p['car_w'] / 2)
        raw = scan[0][~own]
        pts = self.compensate(raw, scan[1] + p['latency'], self.prev, frac)
        # predicted motion must not carry a return from ahead of the car into or behind it
        if len(raw):
            thru = (raw[:, 0] >= p['front']) & (pts[:, 0] < p['front']) & (np.abs(pts[:, 1]) < p['car_w'] / 2)
            pts = np.where(thru[:, None], np.stack([np.full(len(pts), p['front']), pts[:, 1]], 1), pts)
        x, y = pts[:, 0], pts[:, 1]
        pts = pts[(x < X1) & (x > X0) & (np.abs(y) < Y1)]
        m = lane['mask']
        if self.size != (m.shape[1], m.shape[0]):
            self._maps((m.shape[1], m.shape[0]), lane.get('roi_bottom', 0.92))
        road = np.where(self.known, m[self.v, self.u] > 0, True)
        on = self._on_road(pts, road)
        ahead = on & (pts[:, 0] < p['front'] + p['look']) & (pts[:, 0] > p['front'] - 0.15)
        if self._confirmed(pts[ahead], t, scan[1], frac):
            self.t_obs = t
        if self.t_obs is None or t - self.t_obs > p['hold']:
            self.t_obs, self.prev = None, lane['steer']
            return self._out(None, 1.0, False, 'clear')
        return self._plan(pts, road, lane)

    def _confirmed(self, cand, t, age, frac):
        """True if the returns ahead are a real obstacle, not a one-scan floor hit.
        Close returns (within `instant` of the bumper) count at once; farther ones only after `confirm`
        consecutive scans with returns at about the same place. A verifier stop counts the same way."""
        p = self.p
        enough = len(cand) >= p['min_points']
        if self.t_scan is None or abs((t - age) - self.t_scan) > 0.02:          # a new scan arrived
            self.t_scan = t - age
            self.n_gate = self.n_gate + 1 if self.gated else 0
            if enough:
                old = self.seen
                if self.t_seen is not None and len(old):      # where last scan's returns are now
                    old = old - [self.p['v_full'] * frac * (t - self.t_seen), 0.0]
                same = len(old) and (np.hypot(cand[:, None, 0] - old[None, :, 0], cand[:, None, 1] - old[None, :, 1])
                                     .min(axis=1) <= p['confirm_d']).sum() >= p['min_points']
                self.n_seen = self.n_seen + 1 if same else 1
                self.seen, self.t_seen = cand, t
            else:
                self.n_seen, self.seen = 0, np.zeros((0, 2))
        close = enough and (cand[:, 0] < p['front'] + p['instant']).sum() >= p['min_points']
        return close or (enough and self.n_seen >= p['confirm']) or self.n_gate >= max(1, p['confirm'])

    def _on_road(self, pts, road):
        """a return is on the road if the ground just in front of it (towards the camera) is road"""
        if not len(pts):
            return np.zeros(0, bool)
        dx, dy = pts[:, 0] - self.p['cam_x'], pts[:, 1]
        d = np.maximum(np.hypot(dx, dy), 1e-6)
        votes = np.zeros(len(pts), int)
        for back in (0.05, 0.08, 0.11):
            i, j, ok = self._cell(pts[:, 0] - dx / d * back, pts[:, 1] - dy / d * back)
            hit = np.zeros(len(pts), bool)
            hit[ok] = road[i[ok], j[ok]] & self.known[i[ok], j[ok]]
            votes += hit
        close = (pts[:, 0] < self.p['cam_x'] + 0.25) & (np.abs(pts[:, 1]) < self.p['car_w'] / 2 + 0.06)
        return (votes >= 2) | close

    def _plan(self, pts, road, lane):
        p = self.p
        occ = np.full((NX, NY), 255, np.uint8)
        i, j, ok = self._cell(pts[:, 0], pts[:, 1]) if len(pts) else (np.zeros(0, int),) * 2 + (np.zeros(0, bool),)
        occ[i[ok], j[ok]] = 0
        free = road.copy()
        # what lies behind a LiDAR return cannot be judged by the camera: do not call it off-road
        ox = p['cam_x']
        ang = np.arctan2(self.gy, self.gx - ox)
        rng = np.hypot(self.gx - ox, self.gy)
        for a, r in self._shadow(pts):
            free |= (np.abs(ang - a) < 0.06 + 0.02 / r) & (rng > r - 0.06)
        dobs = cv2.distanceTransform(occ, cv2.DIST_L2, 5) * RES if (occ == 0).any() else np.full((NX, NY), 9.0, np.float32)
        # right next to a return the picture shows the obstacle itself: LiDAR decides there
        free |= dobs < 0.12
        f8 = free.astype(np.uint8) * 255
        doff = cv2.distanceTransform(f8, cv2.DIST_L2, 5) * RES if (f8 == 0).any() else np.full((NX, NY), 9.0, np.float32)
        co = dobs[self.ix, self.iy].min(axis=1) - self.radius               # step x path
        ce = doff[self.ix, self.iy].min(axis=1) - p['car_w'] / 2
        step = np.arange(1, co.shape[0] + 1) * self.ds
        ce0 = min(doff[self._cell(b, 0.0)[0], self._cell(b, 0.0)[1]] for b in self.body) - p['car_w'] / 2
        over = max(p['edge_over'], 0.01 - ce0)          # already over the edge: only forbid getting worse
        bad = (co < p['clear']) | (ce < -over)
        # never freeze inside an existing violation: from a tight spot, paths that open up stay legal
        c0 = min(dobs[self._cell(b, 0.0)[0], self._cell(b, 0.0)[1]] for b in self.body) - self.radius
        if c0 < p['clear']:
            bad &= ~((co > c0 + 0.005) & (co > 0.0) & (step[:, None] < 0.30) & (ce >= -over))
        n_free = np.where(bad.any(axis=0), bad.argmax(axis=0), co.shape[0])
        length = n_free * self.ds
        alive = np.arange(co.shape[0])[:, None] < n_free
        cnt = np.maximum(1, n_free)
        so = (np.clip((p['soft'] - co) / p['soft'], 0, 2) ** 2 * alive).sum(0) / cnt
        se = (np.clip((0.06 - ce) / 0.06, 0, 2) ** 2 * alive).sum(0) / cnt
        cost = 5.0 * (1 - length / p['reach']) + 0.8 * so + 0.5 * se + p['w_lane'] * np.abs(self.s1 - lane['steer']) + \
            p['w_keep'] * np.abs(self.s1 - self.prev) + 0.05 * np.abs(self.s1 - self.s2)
        b = int(np.argmin(cost))
        self.prev = float(self.s1[b])
        stop = length[b] < p['stop_len']
        near = min(1.0, max(0.0, (length[b] - p['stop_len']) / 0.35) + 0.5)
        return self._out(self.prev, p['slow'] * near, stop, 'blocked' if stop else 'avoiding', float(length[b]))

    def _shadow(self, pts):
        """(bearing, range) of the returns, one per ~3 deg"""
        out = {}
        for px, py in pts:
            a, r = math.atan2(py, px - self.p['cam_x']), math.hypot(px - self.p['cam_x'], py)
            if px > self.p['cam_x'] and r > 0.05:
                k = int(round(a / 0.05))
                if k not in out or r < out[k][1]:
                    out[k] = (a, r)
        return list(out.values())

    @staticmethod
    def _out(steer, scale, stop, why, length=None):
        return dict(steer=steer, scale=0.0 if stop else scale, stop=stop, why=why, length=length)
