#!/usr/bin/env python
"""Closed-loop test of jetracer_llm.lane on the sample Speed Track of the rules (no ROS, no car).

    python tools/sim_track.py                    # one run with default assumptions
    python tools/sim_track.py --suite            # many conditions (direction, light, floor, pose...)
    python tools/sim_track.py --save out_dir     # also save debug pictures

ASSUMPTIONS (unknown until measured on the real car/track): road width 0.45 m, camera 0.12 m high,
pitched 20 deg down, equidistant 160-deg lens squeezed to 224x224 like the lab notebook, actuator
delay 0.10 s, servo lag 0.10 s. A pass here shows the LOGIC works; it is not a lap-time prediction.
"""
from __future__ import division, print_function
import argparse
import math
import os
import sys
from collections import deque
try:
    import cv2  # type: ignore[import-not-found]
except ImportError:
    raise SystemExit('OpenCV is required; install it with "pip install opencv-python"')
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from jetracer_llm import lane as L
from jetracer_llm import avoid as A

TRACK = os.path.join(HERE, 'assets', 'speed_track_sample.png')
ROAD_PX = 40.0                         # road width in the picture
UP = 4                                 # picture upscaling
WHEELBASE, STEER_MAX = 0.17, math.radians(30)
CAR_W, FRONT = 0.18, 0.25


class Track(object):
    def __init__(self, road_w=0.45, floor='white', line=True, light=1.0, road_l=30, line_col=(20, 110, 240),
                 glare=0, shade=0.0):
        """floor 'red' + line_col white = the organiser's test mat (btc photo).
        glare: number of bright grey reflections painted on the road; shade: +- lightness drift of the road."""
        src = cv2.imread(TRACK)
        if src is None:
            raise SystemExit('missing ' + TRACK)
        src = cv2.copyMakeBorder(src, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        big = cv2.resize(src, None, fx=UP, fy=UP, interpolation=cv2.INTER_CUBIC)
        dark = big.max(axis=2) < 110
        n, lab, st, _ = cv2.connectedComponentsWithStats(dark.astype(np.uint8))
        self.road = lab == (1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])))
        self.mpp = road_w / (ROAD_PX * UP)                         # metres per pixel
        col = {'white': (235, 235, 235), 'grey': (120, 120, 120), 'dark': (45, 45, 45),
               'wood': (90, 140, 180), 'red': (95, 80, 220)}[floor]
        rng = np.random.RandomState(0)
        img = np.empty(big.shape, np.float32)
        img[:] = col
        img[self.road] = (road_l, road_l, road_l)
        if shade:                                                  # slow lightness drift along the road
            h, w = self.road.shape
            g = cv2.resize(rng.uniform(-1, 1, (6, 12)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC)
            img[self.road] += (shade * g[self.road])[:, None]
        if glare:                                                  # specular patches lying on the road
            ys, xs = np.where(self.road)
            pat = np.zeros(self.road.shape, np.uint8)
            for k, i in enumerate(rng.choice(len(xs), glare, replace=False)):
                ax = int(rng.uniform(0.03, 0.12) / self.mpp)
                cv2.ellipse(pat, (int(xs[i]), int(ys[i])), (ax, max(2, int(ax * rng.uniform(0.2, 0.6)))),
                            rng.uniform(0, 180), 0, 360, k % 4 + 1, -1)
            for k in range(4):                                     # four brightness levels
                img[(pat == k + 1) & self.road] = road_l + 60 + 35 * k
        if line:
            k = max(3, int(0.02 / self.mpp)) | 1                   # ~2 cm border line
            edge = cv2.dilate(self.road.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
            img[edge & ~self.road] = line_col
        img += rng.randint(-6, 7, img.shape[:2]).astype(np.float32)[:, :, None]
        self.img = np.clip(img * light, 0, 255).astype(np.uint8)
        self.boxes = []                # (x, y, half_x, half_y, height, bgr)
        self.edge = cv2.distanceTransform(self.road.astype(np.uint8), cv2.DIST_L2, 5) * self.mpp   # m to the line
        self._geodesic()

    def _geodesic(self):
        """distance along the road from a start line on the bottom straight (for laps)"""
        s = 8
        r = self.road[::s, ::s].copy()
        cx, cy = int((300 + 40) * UP / s), int((255 + 40) * UP / s)
        r[cy - 12:cy + 13, cx] = False                             # cut = start line
        d = -np.ones(r.shape, np.float32)
        q = deque((y, cx + 1) for y in range(cy - 12, cy + 13) if r[y, cx + 1])
        for y, x in q:
            d[y, x] = 0
        while q:
            y, x = q.popleft()
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                yy, xx = y + dy, x + dx
                if 0 <= yy < r.shape[0] and 0 <= xx < r.shape[1] and r[yy, xx] and d[yy, xx] < 0:
                    d[yy, xx] = d[y, x] + 1
                    q.append((yy, xx))
        self.geo, self.gs, self.gmax = d, s, d.max()

    def px(self, x, y):
        return x / self.mpp, y / self.mpp

    def on_road(self, x, y):
        u, v = self.px(x, y)
        u, v = int(round(u)), int(round(v))
        return 0 <= v < self.road.shape[0] and 0 <= u < self.road.shape[1] and self.road[v, u]

    def progress(self, x, y):
        u, v = self.px(x, y)
        d = self.geo[min(self.geo.shape[0] - 1, int(v / self.gs)), min(self.geo.shape[1] - 1, int(u / self.gs))]
        return None if d < 0 else d / self.gmax

    def add_box(self, x, y, sx, sy, height, colour):
        self.boxes.append((x, y, sx / 2.0, sy / 2.0, height, colour))

    def at(self, frac, lateral):
        """(x, y, heading) at a fraction of the lap (counted along +x on the bottom straight),
        lateral > 0 = right of the centre line for that travel direction."""
        band = (self.geo >= 0) & (np.abs(self.geo / self.gmax - frac) < 0.004)
        ys, xs = np.where(band)
        c = np.array([xs.mean(), ys.mean()]) * self.gs * self.mpp
        b2 = (self.geo >= 0) & (np.abs(self.geo / self.gmax - frac - 0.012) < 0.004)
        y2, x2 = np.where(b2)
        d = np.array([x2.mean(), y2.mean()]) * self.gs * self.mpp - c
        d /= np.linalg.norm(d)
        return c[0] - d[1] * lateral, c[1] + d[0] * lateral, math.atan2(d[1], d[0])

    def lidar(self, x, y, yaw, rng, n=360, height=0.15, noise=0.008, drop=0.03, poles=()):
        """ranges for angles -pi..pi (ROS: + = left) from a LiDAR at (x, y); room walls included"""
        a = -math.pi + np.arange(n) * 2 * math.pi / n
        w = yaw - a                                        # picture y axis points down
        dx, dy = np.cos(w), np.sin(w)
        dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
        dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
        W, H = self.img.shape[1] * self.mpp, self.img.shape[0] * self.mpp
        best = np.minimum(np.maximum((-1.0 - x) / dx, (W + 1.0 - x) / dx),
                          np.maximum((-1.0 - y) / dy, (H + 1.0 - y) / dy))
        for bx, by, hx, hy, h, _ in list(self.boxes) + [(q[0], q[1], .03, .03, 9.0, None) for q in poles]:
            if h < height:
                continue                                   # below the scan plane: invisible
            t1, t2 = (bx - hx - x) / dx, (bx + hx - x) / dx
            t3, t4 = (by - hy - y) / dy, (by + hy - y) / dy
            lo = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
            hi = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
            best = np.where((lo <= hi) & (lo > 0) & (lo < best), lo, best)
        r = best + rng.normal(0, noise, n)
        r[(rng.rand(n) < drop) | (r < 0.15) | (r > 8.0)] = np.inf
        return r

    def clearance(self, x, y):
        """m from (x, y) to the border line; 0 = on or beyond the line"""
        u, v = self.px(x, y)
        u, v = int(round(u)), int(round(v))
        if 0 <= v < self.edge.shape[0] and 0 <= u < self.edge.shape[1]:
            return float(self.edge[v, u])
        return 0.0

    def car_hits(self, x, y, yaw, w=0.20, front=0.25, rear=0.06):
        c, s = math.cos(yaw), math.sin(yaw)
        f = np.linspace(-rear, front, 14)
        l = np.linspace(-w / 2, w / 2, 9)
        fx, lx = [g.ravel() for g in np.meshgrid(f, l)]
        px, py = x + fx * c - lx * s, y + fx * s + lx * c
        return any(((np.abs(px - b[0]) <= b[2]) & (np.abs(py - b[1]) <= b[3])).any() for b in self.boxes)


class Camera(object):
    """Equidistant lens, 1280x720 squeezed to 224x224 (as in Jetson.ipynb)."""

    def __init__(self, height=0.12, pitch_deg=20.0, fwd=0.15, hfov=160.0, out=224, yaw_deg=0.0):
        f = 640.0 / math.radians(hfov / 2)
        uu, vv = np.meshgrid((np.arange(out) + .5) * 1280 / out - 640, (np.arange(out) + .5) * 720 / out - 360)
        r = np.hypot(uu, vv)
        th = r / f
        s = np.where(r > 1e-6, np.sin(th) / np.maximum(r, 1e-6), 1.0 / f)
        cx, cy, cz = uu * s, vv * s, np.cos(th)                    # right, down, forward
        a = math.radians(pitch_deg)
        dn, fw = cy * math.cos(a) + cz * math.sin(a), cz * math.cos(a) - cy * math.sin(a)
        b = math.radians(yaw_deg)
        fw, cx = fw * math.cos(b) - cx * math.sin(b), fw * math.sin(b) + cx * math.cos(b)
        hz = np.maximum(np.hypot(fw, cx), 1e-9)
        self.h, self.fwd = height, fwd
        self.ux, self.uy, self.drop = fw / hz, cx / hz, dn / hz     # direction, drop per metre
        g = np.where(dn > 1e-3, height / np.maximum(dn, 1e-3), 1e6)
        self.X, self.Y = fwd + fw * g, cx * g                      # forward, right [m]
        self.ground = (dn > 1e-3) & (np.hypot(self.X, self.Y) < 8)

    def view(self, trk, x, y, yaw, rng, noise=5.0):
        c, s = math.cos(yaw), math.sin(yaw)                        # image axes: x right, y down
        wx, wy = x + self.X * c - self.Y * s, y + self.X * s + self.Y * c
        img = cv2.remap(trk.img, (wx / trk.mpp).astype(np.float32), (wy / trk.mpp).astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32)
        img[~self.ground] = (150, 150, 150)                        # wall / background
        if trk.boxes:                                              # 3-D boxes hide what is behind them
            ox, oy = x + self.fwd * c, y + self.fwd * s
            dx, dy = self.ux * c - self.uy * s, self.ux * s + self.uy * c
            dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
            dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
            tg = np.where(self.drop > 1e-6, self.h / np.maximum(self.drop, 1e-6), 1e9)
            near = np.full(dx.shape, 1e9)
            for bx, by, hx, hy, h, col in trk.boxes:
                t1, t2 = (bx - hx - ox) / dx, (bx + hx - ox) / dx
                t3, t4 = (by - hy - oy) / dy, (by + hy - oy) / dy
                lo = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
                hi = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
                z = np.minimum(self.h - self.drop * lo, self.h - self.drop * hi)
                hit = (lo <= hi) & (lo > 0.02) & (lo < tg) & (z <= h) & (lo < near)
                img[hit] = col
                near[hit] = lo[hit]
        return np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)


def run(trk, cam, vmax=0.8, reverse=False, seconds=240, laps=2, fps=15, delay=0.10, servo_tau=0.10,
        y0=0.0, yaw0=0.0, seed=0, save=None, lane_kw=None, steer_trim=0.0,
        avoid_kw=None, start=None, lidar_hz=7.0, lidar_delay=0.10, lidar_fail=None, poles=(), lidar_yaw=0.0,
        stuck=6.0, grip=None):
    """grip: largest lateral acceleration [m/s^2] the tyres hold (None = no slip). Above it the car
    turns less than the wheels point (understeer), as on the glossy mat."""
    rng = np.random.RandomState(seed)
    x, y = (300 + 40) * UP * trk.mpp, (255 + 40) * UP * trk.mpp + y0
    x += -0.15 if reverse else 0.15
    yaw = (math.pi if reverse else 0.0) + math.radians(yaw0)
    if start is not None:
        x, y, yaw = trk.at(start[0], start[1])
    lf = L.LaneFollower(**(lane_kw or {}))
    av = A.Avoider(**avoid_kw) if avoid_kw is not None else None
    scans, next_scan, o, still, whys, frac = [], 0.0, dict(steer=None, scale=1.0), 0.0, [], 0.0
    lf.learn_road([cam.view(trk, x, y, yaw, rng) for _ in range(5)])
    v = delta = 0.0
    pend, tgt = deque(), (0.0, 0.0)
    sub = 5
    dt = 1.0 / fps / sub
    last, total, off, off_centre, n, t, vs = trk.progress(x, y), 0.0, 0, 0, 0, 0.0, []
    margin = 9.0                                                   # smallest wheel-to-line distance seen
    frames = int(seconds * fps)
    for k in range(frames):
        img = cam.view(trk, x, y, yaw, rng)
        if av is not None:
            while t >= next_scan:
                next_scan += 1.0 / lidar_hz
                if not (lidar_fail and t > lidar_fail):
                    lx, ly = x + 0.10 * math.cos(yaw), y + 0.10 * math.sin(yaw)
                    scans.append((t, trk.lidar(lx, ly, yaw + lidar_yaw, rng, poles=poles)))
            ready = [q for q in scans if q[0] + lidar_delay <= t]
        r = lf.update(img, t)
        if av is not None:
            sc = None
            if ready:
                pts, share = A.scan_to_points(ready[-1][1], -math.pi, 2 * math.pi / 360, 0.15, 8.0, av.p)
                sc = (pts, t - ready[-1][0], share)
            o = av.update(sc, r, t, frac)
            whys.append(o['why'].split(',')[0])
        st = r['steer'] if o['steer'] is None else o['steer']
        frac = lf.ramp(r['throttle'] * o['scale'], t)
        if av is not None:
            frac = av.gate(sc, st, frac)
        lf.applied(frac)
        if o['steer'] is not None:
            lf.steer = st                                          # bumpless return to lane following
        pend.append((t + delay, st, frac))
        if save and k % 10 == 0:
            cv2.imwrite(os.path.join(save, '%04d.png' % k), L.overlay(img, r))
        for _ in range(sub):
            while pend and pend[0][0] <= t:
                _, a, b = pend.popleft()
                tgt = (a, b)
            delta += (max(-1, min(1, tgt[0] + steer_trim)) * STEER_MAX - delta) * dt / servo_tau
            v += max(-2.0 * dt, min(1.5 * dt, tgt[1] * vmax - v))
            k = math.tan(delta) / WHEELBASE
            if grip is not None and v > 0.05:
                k = math.copysign(min(abs(k), grip / (v * v)), k)  # tyres slide: less turn than steered
            yaw += v * k * dt                                      # y axis points down: + = right
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            t += dt
        c, s = math.cos(yaw), math.sin(yaw)
        wheels = [(fx, sy * CAR_W / 2) for fx in (0.0, WHEELBASE) for sy in (-1, 1)]
        if trk.boxes and trk.car_hits(x, y, yaw):
            return dict(ok=False, why='HIT at %.2f m/s [%s]' % (v, o.get('why')), laps=total, t=t, off=off / max(1, n), v=np.mean(vs), x=x, y=y, whys=whys, margin=margin)
        still = still + 1.0 / fps if v < 0.02 and t > 1 else 0.0
        if still > stuck:
            return dict(ok=False, why='STOPPED [%s]' % o.get('why'), laps=total, t=t, off=off / max(1, n), v=np.mean(vs), x=x, y=y, whys=whys, margin=margin)
        out = sum(not trk.on_road(x + fx * c - ly * s, y + fx * s + ly * c) for fx, ly in wheels)
        if t > 1:
            margin = min([margin] + [trk.clearance(x + fx * c - ly * s, y + fx * s + ly * c) for fx, ly in wheels])
        n += 1
        off += out > 0
        vs.append(v)
        mid = trk.on_road(x + WHEELBASE / 2 * c, y + WHEELBASE / 2 * s)
        off_centre = off_centre + 1 if not mid else 0
        pr = trk.progress(x, y)
        if pr is not None and last is not None:
            d = pr - last
            if d > 0.5: d -= 1.0
            if d < -0.5: d += 1.0
            total += -d if reverse else d
        if pr is not None:
            last = pr
        if off_centre > fps * 0.7:
            return dict(ok=False, why='left the road', laps=total, t=t, off=off / n, v=np.mean(vs), x=x, y=y, whys=whys, margin=margin)
        if total >= laps:
            return dict(ok=True, why='done', laps=total, t=t, off=off / n, v=np.mean(vs), x=x, y=y, whys=whys, margin=margin)
    return dict(ok=False, why='timeout', laps=total, t=t, off=off / n, v=np.mean(vs), x=x, y=y, whys=whys, margin=margin)


def show(name, r):
    print('%-40s %-5s laps=%.2f t=%5.1fs v=%.2f wheel-off=%4.1f%%  %s' % (
        name, 'PASS' if r['ok'] else 'FAIL', r['laps'], r['t'], r['v'], 100 * r['off'],
        '' if r['ok'] else r['why'] + ' at (%.1f, %.1f) m' % (r['x'], r['y'])))
    return r['ok']


def suite():
    C = Camera
    cases = [('nominal, clockwise/ccw A', {}, {}, {}), ('nominal, other direction', {}, {}, dict(reverse=True)),
             ('slow 0.5 m/s', {}, {}, dict(vmax=0.5)), ('fast 1.2 m/s', {}, {}, dict(vmax=1.2)),
             ('start 8 cm off centre, 12 deg', {}, {}, dict(y0=0.08, yaw0=-12)),
             ('floor grey', dict(floor='grey'), {}, {}), ('floor wood', dict(floor='wood'), {}, {}),
             ('floor DARK, only line separates', dict(floor='dark'), {}, {}),
             ('no border line, white floor', dict(line=False), {}, {}),
             ('dim light x0.45', dict(light=0.45), {}, {}), ('bright light x1.3, grey road', dict(light=1.3, road_l=70), {}, {}),
             ('camera pitch 10 deg', {}, dict(pitch_deg=10), {}), ('camera pitch 30 deg', {}, dict(pitch_deg=30), {}),
             ('camera height 0.18 m', {}, dict(height=0.18), {}), ('camera yaw error 4 deg', {}, dict(yaw_deg=4), {}),
             ('steering trim error 0.12', {}, {}, dict(steer_trim=0.12)),
             ('delay 0.20 s', {}, {}, dict(delay=0.20)), ('delay 0.30 s', {}, {}, dict(delay=0.30)),
             ('10 fps', {}, {}, dict(fps=10)), ('30 fps', {}, {}, dict(fps=30)),
             ('road 0.35 m wide', dict(road_w=0.35), {}, {}), ('road 0.60 m wide', dict(road_w=0.60), {}, {})]
    good = 0
    for name, tk, ck, rk in cases:
        good += show(name, run(Track(**tk), C(**ck), **rk))
    print('%d / %d conditions: 2 laps without leaving the road' % (good, len(cases)))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--suite', action='store_true')
    ap.add_argument('--save')
    ap.add_argument('--vmax', type=float, default=0.8)
    ap.add_argument('--reverse', action='store_true')
    a = ap.parse_args()
    if a.save and not os.path.isdir(a.save):
        os.makedirs(a.save)
    if a.suite:
        suite()
    else:
        show('single run', run(Track(), Camera(), vmax=a.vmax, reverse=a.reverse, save=a.save))
