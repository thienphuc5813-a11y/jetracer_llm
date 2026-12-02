"""Training-free lane follower for the Speed Track (dark road, coloured border line).

Needs only numpy + OpenCV (3.2 .. 5.x), no ROS, Python 2.7 / 3.
Pipeline per frame:
  1. road model  : median Lab colour of a patch just ahead of the car (learnt at start, on road)
  2. road mask   : pixels close to the road colour AND not border-line coloured
  3. trace       : from the bottom row upwards, follow the run of road pixels connected to the
                   row below; if an obstacle splits the road, take the wider side
  4. controller  : PD on the weighted horizontal offset; speed from visible road and steering

Output: steering in [-1, 1] (+ = right) and throttle fraction in [0, 1]. No metric calibration.
"""
from __future__ import division
import cv2
import numpy as np

DEFAULTS = dict(
    size=(160, 120),          # processing size (w, h); the whole frame is resized to this
    roi_top=0.42,             # first usable row (fraction of height): below the horizon. Sim camera: ~0.6 m ahead.
                              # 0.36 sees farther; helped only at some latencies in the sim (try on the car)
    roi_bottom=0.92,          # last usable row: above the car's own bumper in the image
    patch=(0.40, 0.60, 0.78, 0.92),  # x0, x1, y0, y1 of the road-colour sample (adapt)
    learn_x=(0.20, 0.80),     # start-up sample: these columns of the patch rows, darkest of 5 cells
    tol_l=70.0,               # allowed lightness difference (Lab, 0..255); 45 left holes on the btc photo
    tol_c=22.0,               # allowed chroma difference
    glare_gap=0.35,           # fill bright grey gaps between two road runs up to this share of the width
                              # (reflections on the glossy mat); 0 = off
    line_hue=(3, 25),         # border-line hue range (OpenCV 0..179); orange by default
    line_min_s=90, line_min_v=80,
    min_run=6,                # px, shortest accepted run of road in one row
    min_rows=6,               # fewer traced rows than this = lane lost
    near_weight=0.35,         # weight of the nearest row relative to the farthest (1 = equal)
    kp=2.6, kd=0.15, d_alpha=0.5,
    k_ff=0.0,                 # steering per unit of `bend` (bend ahead): turn in earlier. Sim: 0.25 helped at one
                              # latency, cut the inner line at others / with a high camera. Off by default
    steer_max=1.0, steer_rate=8.0,   # per second
    v_min=0.25, v_max=1.0,           # throttle fraction of the user's --max-throttle
    v_curve=1.0,                     # how strongly steering reduces speed
    v_bend=0.6, bend_full=0.2,       # slow down for a bend AHEAD: far part of the road shifted sideways
                                     # against the near part by bend_full (of half the width) -> speed x (1 - v_bend)
    accel=0.4,                # throttle fraction may rise by at most this per second (falls at once): soft start,
                              # gentle speed-up after a bend / an obstacle. 0 = off. Applied by ramp()
    junction_w=1.5,           # a traced row wider than this x the learnt road width belongs to a junction
    junction_cut=1.05,        # ... or reaching one image border and wider than this x the learnt width
    line_rows=10,             # a stop line may hide at most this many rows of road (thicker = road ended)
    line_cover=0.6,           # share of the road width that must be bright & colourless to be a stop line
    turn_ff=0.35,             # steering added while mode is left (-) / right (+): junction turns are tight.
                              # sim_city: 0 -> 3/5 cases, 0.35 -> 4/5 at 0.5 m/s, 5/5 at 0.8 m/s. Tune on the mat
    lost_hold=0.4,            # s: keep last steering at v_min, then stop
    adapt=0.0)                # 0 = keep the start-up road colour; >0 = slow online update


def params(**kw):
    bad = set(kw) - set(DEFAULTS)
    if bad:
        raise ValueError('unknown lane parameter(s): %s' % ', '.join(sorted(bad)))
    p = dict(DEFAULTS)
    p.update(kw)
    return p


def _runs(row):
    """[(start, end_exclusive), ...] of nonzero runs in a 1-D array."""
    d = np.diff(np.concatenate(([0], (row > 0).astype(np.int8), [0])))
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0]))


class LaneFollower(object):
    def __init__(self, **kw):
        self.p = params(**kw)
        self.road = None                 # Lab colour of the road
        self.width = {}                  # row -> typical road width (px), learnt online
        self.mode = 'centre'             # centre | straight | left | right (set by the behaviour layer)
        self.junction = self.junction_near = 0.0   # share of traced rows (all / near half) wider than junction_w x width
        self.reset_control()

    def reset_control(self):
        self.err = self.derr = self.steer = 0.0
        self.t_prev = self.t_seen = None
        self.v_ramp, self.t_ramp = 0.0, None     # the run starts from standstill

    def ramp(self, want, t):
        """Acceleration limit on the final throttle fraction (after the avoider, before the verifier).
        Rises by at most accel per second, falls at once. Call with the frame time; afterwards report
        what was really applied with applied() so a verifier stop also restarts the ramp."""
        a = self.p['accel']
        dt = 0.0 if self.t_ramp is None else min(0.5, max(0.0, t - self.t_ramp))
        self.t_ramp = t
        self.v_ramp = want if a <= 0 else min(want, self.v_ramp + a * dt)
        return self.v_ramp

    def applied(self, frac):
        self.v_ramp = min(self.v_ramp, frac)

    # ---------- vision ----------
    def _prep(self, bgr):
        small = cv2.resize(bgr, self.p['size'], interpolation=cv2.INTER_AREA)
        small = cv2.GaussianBlur(small, (3, 3), 0)
        return small, cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)

    def _patch(self, lab):
        h, w = lab.shape[:2]
        x0, x1, y0, y1 = self.p['patch']
        s = lab[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)].reshape(-1, 3)
        return np.median(s, axis=0)

    def learn_road(self, frames):
        """Call once with a few frames while the car stands on the road.
        The rows of the sample patch, across learn_x, are split into 5 cells and the DARKEST cell is
        taken: the black road is the darkest thing in front of the car, a reflection is not."""
        _, _, y0, y1 = self.p['patch']
        x0, x1 = self.p['learn_x']
        labs = [self._prep(f)[1] for f in frames]
        h, w = labs[0].shape[:2]
        e = np.linspace(x0, x1, 6)
        cands = [np.median([l[int(y0 * h):int(y1 * h), int(e[k] * w):int(e[k + 1] * w)].reshape(-1, 3)
                            for l in labs], axis=(0, 1)) for k in range(5)]
        self.road = min(cands, key=lambda c: c[0])
        return self.road

    def mask(self, small, lab):
        p, r = self.p, self.road
        ok_l = np.abs(lab[:, :, 0] - r[0]) < p['tol_l']
        ok_c = np.hypot(lab[:, :, 1] - r[1], lab[:, :, 2] - r[2]) < p['tol_c']
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        line = ((hsv[:, :, 0] >= p['line_hue'][0]) & (hsv[:, :, 0] <= p['line_hue'][1]) &
                (hsv[:, :, 1] >= p['line_min_s']) & (hsv[:, :, 2] >= p['line_min_v']))
        line = cv2.dilate(line.astype(np.uint8), np.ones((3, 3), np.uint8))
        m = (ok_l & ok_c & (line == 0)).astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        # glare: brighter than the road but just as colourless (white/grey). A white border line or
        # white floor looks the same, so trace() bridges such a gap only between two road runs of
        # one row, and only if the bridged run is no wider than the road in the row below.
        self.glare = (lab[:, :, 0] >= r[0] + p['tol_l']) & ok_c     # too bright for road, not coloured
        return m

    def _bridge(self, m, y, prev):
        """Road runs of row y, neighbours separated by glare merged (see mask()); m is updated
        so that the avoider sees the bridged road too."""
        p, g, w = self.p, getattr(self, 'glare', None), m.shape[1]
        rs = _runs(m[y])
        if p['glare_gap'] <= 0 or g is None or g.shape != m.shape or len(rs) < 2:
            return rs
        out = [rs[0]]
        for b in rs[1:]:
            a = out[-1]
            wide = prev is not None and b[1] - a[0] > 1.15 * (prev[1] - prev[0]) + 3
            if b[0] - a[1] <= p['glare_gap'] * w and not wide and g[y, a[1]:b[0]].all():
                out[-1] = (a[0], b[1])
                m[y, a[1]:b[0]] = 1
            else:
                out.append(b)
        return out

    def trace(self, m):
        """[(row, left, right_exclusive, centre)] from near to far."""
        p = self.p
        h, w = m.shape
        y0, y1 = int(p['roi_bottom'] * h) - 1, int(p['roi_top'] * h)
        out, prev = [], None
        n_rows = n_wide = near_rows = near_wide = gap = 0
        self.stop_line = None                     # nearest row of a bright band across the road
        y_mid = (y0 + y1) // 2                    # rows below this = the near half of the region
        g = getattr(self, 'glare', None)
        for y in range(y0, y1 - 1, -1):
            rs = [r for r in self._bridge(m, y, prev) if r[1] - r[0] >= p['min_run']]
            if prev is not None:
                rs = [r for r in rs if min(r[1], prev[1]) - max(r[0], prev[0]) >= 2]
            if not rs:
                if prev is None:
                    continue                      # nothing yet: try the next row up
                # a stop line: bright, colourless, across most of the road -> step over it
                if (g is not None and g.shape == m.shape and gap < p['line_rows'] and
                        g[y, prev[0]:prev[1]].mean() >= p['line_cover']):
                    gap += 1
                    if self.stop_line is None:
                        self.stop_line = y
                    continue
                break                             # road ended (bend / obstacle / horizon)
            gap = 0
            if prev is None:                      # start: the run nearest to the image centre
                r = min(rs, key=lambda q: max(0, q[0] - w / 2, w / 2 - q[1]))
            elif self.mode == 'left':             # at a fork keep the branch we want
                r = min(rs, key=lambda q: q[0])
            elif self.mode == 'right':
                r = max(rs, key=lambda q: q[1])
            else:
                r = max(rs, key=lambda q: q[1] - q[0])
            wd = self.width.get(y)
            # junction row: much wider than the learnt road; road from one image border to the other
            # (near the car the fisheye shows the plain road already ~2/3 of the width); or a side road
            # opening into one image border (T junction: only ~5-30 % wider; an off-centre car shows LESS)
            run = r[1] - r[0]
            cut = (r[0] <= 0) + (r[1] >= w)
            wide = wd is not None and (run > min(p['junction_w'] * wd, 0.97 * w) or cut == 2 or
                                       (cut == 1 and run > p['junction_cut'] * wd))
            n_rows, n_wide = n_rows + 1, n_wide + wide
            if y >= y_mid:
                near_rows, near_wide = near_rows + 1, near_wide + wide
            c = None if (wide and self.mode == 'straight') else self._centre(y, r, w, wide)
            if c is not None:                     # 'straight' skips the crossing rows, keeps tracing
                out.append((y, r[0], r[1], c))
            prev = r
        self.junction = n_wide / float(max(1, n_rows))
        self.junction_near = near_wide / float(max(1, near_rows))   # the junction has reached the car
        return out

    def _centre(self, y, r, w, wide=False):
        """Run centre; if one border is outside the image, use the learnt road width.
        mode 'left' / 'right': follow that border at half the learnt width (turns at a junction,
        where the other border goes on but this one opens into the side road)."""
        l, e = r
        cut_l, cut_r = l <= 0, e >= w
        wd = self.width.get(y)
        if self.mode in ('left', 'right') and wd is not None:
            return l + wd / 2.0 if self.mode == 'left' else e - wd / 2.0
        if not cut_l and not cut_r:
            wd = float(e - l)
            if not wide:                          # a junction must not teach the road width
                self.width[y] = wd if y not in self.width else 0.95 * self.width[y] + 0.05 * wd
            return (l + e) / 2.0
        wd = self.width.get(y)
        if wd is not None and cut_l != cut_r:
            # the border that IS visible decides; never move towards the visible side
            return min((l + e) / 2.0, e - wd / 2.0) if cut_l else max((l + e) / 2.0, l + wd / 2.0)
        return (l + e) / 2.0

    # ---------- control ----------
    def update(self, bgr, t):
        """Process one frame captured at time t (s). Returns a dict."""
        p = self.p
        small, lab = self._prep(bgr)
        if self.road is None:
            self.road = self._patch(lab)
        m = self.mask(small, lab)
        tr = self.trace(m)
        dt = 0.0 if self.t_prev is None else max(1e-3, t - self.t_prev)
        self.t_prev = t
        h, w = m.shape
        span = max(1, int(p['roi_bottom'] * h) - int(p['roi_top'] * h))
        visible = len(tr) / float(span)
        if len(tr) < p['min_rows']:
            held = self.t_seen is not None and t - self.t_seen <= p['lost_hold']
            return dict(steer=self.steer, throttle=p['v_min'] if held else 0.0, lost=True,
                        visible=visible, err=self.err, trace=tr, mask=m, roi_bottom=p['roi_bottom'],
                    junction=self.junction, junction_near=self.junction_near, mode=self.mode,
                    stop_line=None if self.stop_line is None else self.stop_line / float(h))
        self.t_seen = t
        if p['adapt'] > 0:
            self.road = (1 - p['adapt']) * self.road + p['adapt'] * self._patch(lab)
        wt = np.linspace(p['near_weight'], 1.0, len(tr))
        c = np.array([q[3] for q in tr])
        err = float(np.sum(wt * (c - w / 2.0)) / np.sum(wt) / (w / 2.0))
        if dt > 0:
            self.derr += p['d_alpha'] * ((err - self.err) / dt - self.derr)
        self.err = err
        # bend ahead: centre of the far third of the trace against the near third. It turns while the
        # car is still on the straight, and stays up between the two halves of an S where steer passes 0
        n = max(2, len(c) // 3)
        bend = float((c[-n:].mean() - c[:n].mean()) / (w / 2.0))
        # a short visible road means a sharp bend: the offset there must count more
        gain = p['kp'] * (1.0 + 0.8 * (1.0 - min(1.0, visible)))
        # k_ff: start turning for the bend ahead before the car has drifted off the centre
        turn = {'left': -1.0, 'right': 1.0}.get(self.mode, 0.0) * p['turn_ff']   # a junction turn is tighter
        want = max(-p['steer_max'], min(p['steer_max'], gain * err + p['kd'] * self.derr + p['k_ff'] * bend + turn))
        lim = p['steer_rate'] * dt if dt > 0 else 1.0
        self.steer += max(-lim, min(lim, want - self.steer))
        v = p['v_max'] * min(1.0, visible / 0.8) * min(1.0 - p['v_curve'] * abs(self.steer),
                                                       1.0 - p['v_bend'] * min(1.0, abs(bend) / p['bend_full']))
        return dict(steer=self.steer, throttle=max(p['v_min'], min(p['v_max'], v)), lost=False,
                    visible=visible, err=err, bend=bend, trace=tr, mask=m, roi_bottom=p['roi_bottom'],
                    junction=self.junction, junction_near=self.junction_near, mode=self.mode,
                    stop_line=None if self.stop_line is None else self.stop_line / float(h))


def overlay(bgr, res):
    """Debug picture: road mask tinted green, traced centres red, steering as a bar."""
    h, w = res['mask'].shape
    img = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA).copy()
    g = img.copy()
    g[res['mask'] > 0] = (0, 160, 0)
    img = cv2.addWeighted(img, 0.6, g, 0.4, 0)
    for (y, l, r, c) in res['trace']:
        for x, col in ((l, (255, 0, 0)), (r - 1, (255, 0, 0)), (int(c), (0, 0, 255))):
            img[y, max(0, min(w - 1, int(x)))] = col
    cv2.line(img, (w // 2, 3), (int(w / 2 + res['steer'] * w / 2 * 0.95), 3),
             (0, 0, 255) if res['lost'] else (0, 255, 255), 3)
    return cv2.resize(img, (w * 3, h * 3), interpolation=cv2.INTER_NEAREST)
