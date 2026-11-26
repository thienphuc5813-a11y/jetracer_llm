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
    roi_top=0.42,             # first usable row (fraction of height): below the horizon
    roi_bottom=0.92,          # last usable row: above the car's own bumper in the image
    patch=(0.40, 0.60, 0.78, 0.92),  # x0, x1, y0, y1 of the road-colour sample
    tol_l=45.0,               # allowed lightness difference (Lab, 0..255)
    tol_c=22.0,               # allowed chroma difference
    line_hue=(3, 25),         # border-line hue range (OpenCV 0..179); orange by default
    line_min_s=90, line_min_v=80,
    min_run=6,                # px, shortest accepted run of road in one row
    min_rows=6,               # fewer traced rows than this = lane lost
    near_weight=0.35,         # weight of the nearest row relative to the farthest (1 = equal)
    kp=2.6, kd=0.15, d_alpha=0.5,
    steer_max=1.0, steer_rate=8.0,   # per second
    v_min=0.35, v_max=1.0,           # throttle fraction of the user's --max-throttle
    v_curve=0.8,                     # how strongly steering reduces speed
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
        self.reset_control()

    def reset_control(self):
        self.err = self.derr = self.steer = 0.0
        self.t_prev = self.t_seen = None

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
        """Call once with a few frames while the car stands on the road."""
        self.road = np.median([self._patch(self._prep(f)[1]) for f in frames], axis=0)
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
        return m

    def trace(self, m):
        """[(row, left, right_exclusive, centre)] from near to far."""
        p = self.p
        h, w = m.shape
        y0, y1 = int(p['roi_bottom'] * h) - 1, int(p['roi_top'] * h)
        out, prev = [], None
        for y in range(y0, y1 - 1, -1):
            rs = [r for r in _runs(m[y]) if r[1] - r[0] >= p['min_run']]
            if prev is not None:
                rs = [r for r in rs if min(r[1], prev[1]) - max(r[0], prev[0]) >= 2]
            if not rs:
                if prev is None:
                    continue                      # nothing yet: try the next row up
                break                             # road ended (bend / obstacle / horizon)
            if prev is None:                      # start: the run nearest to the image centre
                r = min(rs, key=lambda q: max(0, q[0] - w / 2, w / 2 - q[1]))
            else:
                r = max(rs, key=lambda q: q[1] - q[0])
            out.append((y, r[0], r[1], self._centre(y, r, w)))
            prev = r
        return out

    def _centre(self, y, r, w):
        """Run centre; if one border is outside the image, use the learnt road width."""
        l, e = r
        cut_l, cut_r = l <= 0, e >= w
        if not cut_l and not cut_r:
            wd = float(e - l)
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
                        visible=visible, err=self.err, trace=tr, mask=m, roi_bottom=p['roi_bottom'])
        self.t_seen = t
        if p['adapt'] > 0:
            self.road = (1 - p['adapt']) * self.road + p['adapt'] * self._patch(lab)
        wt = np.linspace(p['near_weight'], 1.0, len(tr))
        c = np.array([q[3] for q in tr])
        err = float(np.sum(wt * (c - w / 2.0)) / np.sum(wt) / (w / 2.0))
        if dt > 0:
            self.derr += p['d_alpha'] * ((err - self.err) / dt - self.derr)
        self.err = err
        # a short visible road means a sharp bend: the offset there must count more
        gain = p['kp'] * (1.0 + 0.8 * (1.0 - min(1.0, visible)))
        want = max(-p['steer_max'], min(p['steer_max'], gain * err + p['kd'] * self.derr))
        lim = p['steer_rate'] * dt if dt > 0 else 1.0
        self.steer += max(-lim, min(lim, want - self.steer))
        v = p['v_max'] * min(1.0, visible / 0.8) * (1.0 - p['v_curve'] * abs(self.steer))
        return dict(steer=self.steer, throttle=max(p['v_min'], min(p['v_max'], v)), lost=False,
                    visible=visible, err=err, trace=tr, mask=m, roi_bottom=p['roi_bottom'])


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
