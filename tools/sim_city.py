#!/usr/bin/env python
"""Smart City grid (layout of the rules' SEE/SENSE sketch): turning at T and 4-way junctions.

    python tools/sim_city.py                 # every junction case, prints PASS / FAIL
    python tools/sim_city.py --save dbg      # also debug pictures

ASSUMED sizes (unknown until the organisers publish the mat): road 0.45 m, blocks 1.6 / 2.9 x 0.55 m,
orange 2 cm border on the block edges, grey blocks. Uses the camera / car model of sim_track.py.
"""
from __future__ import division, print_function
import argparse
import math
import os
import sys
from collections import deque
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)
from jetracer_llm import lane as L
from jetracer_llm import behavior as B
import sim_track as S

MPP = 0.005


class City(object):
    def __init__(self, road_w=0.45, cols=(1.6, 2.9), rows=(0.55, 0.55), margin=0.6, seed=0):
        self.W, self.mpp, self.boxes = road_w, MPP, []
        xs, x = [], margin                                   # block rectangles
        for c in cols:
            x += road_w
            xs.append((x, x + c))
            x += c
        width = x + road_w + margin
        ys, y = [], margin
        for r in rows:
            y += road_w
            ys.append((y, y + r))
            y += r
        height = y + road_w + margin
        self.x_roads = [margin + road_w / 2] + [b[1] + road_w / 2 for b in xs]      # centre lines
        self.y_roads = [margin + road_w / 2] + [b[1] + road_w / 2 for b in ys]
        H, Wp = int(height / MPP), int(width / MPP)
        road = np.zeros((H, Wp), bool)
        px = lambda v: int(round(v / MPP))
        road[px(margin):px(height - margin), px(margin):px(width - margin)] = True
        for (x0, x1) in xs:
            for (y0, y1) in ys:
                road[px(y0):px(y1), px(x0):px(x1)] = False
        self.road = road
        rng = np.random.RandomState(seed)
        img = np.empty((H, Wp, 3), np.float32)
        img[:] = (205, 205, 205)                             # grey blocks / floor
        img[road] = (30, 30, 30)
        k = max(3, int(0.02 / MPP)) | 1
        edge = (cv2.dilate(road.astype(np.uint8), np.ones((k, k), np.uint8)) > 0) & ~road
        img[edge] = (20, 110, 240)                           # orange border (BGR)
        img += rng.randint(-6, 7, (H, Wp)).astype(np.float32)[:, :, None]
        self.img = np.clip(img, 0, 255).astype(np.uint8)

    def on_road(self, x, y):
        u, v = int(round(x / MPP)), int(round(y / MPP))
        return 0 <= v < self.road.shape[0] and 0 <= u < self.road.shape[1] and self.road[v, u]


def drive(city, x, y, yaw, cmd, seconds=10.0, vmax=0.6, fps=15, delay=0.15, servo_tau=0.10,
          save=None, lane_kw=None, junction_kw=None, seed=0, after=1.0):
    """Lane following; at the first junction take `cmd` (straight / left / right), then centre again.
    Returns dict(heading change deg, on_road share of frames, junction seen, final pose)."""
    rng = np.random.RandomState(seed)
    cam = S.Camera()
    lf = L.LaneFollower(**(lane_kw or {}))
    lf.learn_road([cam.view(city, x, y, yaw, rng) for _ in range(3)])
    yaw0, v, delta, t = yaw, 0.0, 0.0, 0.0
    pend, tgt, sub = deque(), (0.0, 0.0), 5
    dt = 1.0 / fps / sub
    nav = B.Junctions(v_full=vmax, **(junction_kw or {}))
    nav.plan(cmd)
    off, n, t_done, frac, steer = 0, 0, None, 0.0, 0.0
    for k in range(int(seconds * fps)):
        if t_done is not None and t - t_done > after:
            break                                # judged shortly after the junction, not at the next one
        img = cam.view(city, x, y, yaw, rng)
        r = lf.update(img, t)
        lf.mode = nav.update(t, r, frac, steer)   # mode for the next frame
        if nav.done and t_done is None:
            t_done = t
        steer = r['steer']
        frac = lf.ramp(r['throttle'], t)
        lf.applied(frac)
        pend.append((t + delay, r['steer'], frac))
        if save and k % 3 == 0:
            cv2.imwrite(os.path.join(save, '%s_%04d.png' % (cmd, k)), L.overlay(img, r))
        for _ in range(sub):
            while pend and pend[0][0] <= t:
                _, a, b = pend.popleft()
                tgt = (a, b)
            delta += (max(-1, min(1, tgt[0])) * S.STEER_MAX - delta) * dt / servo_tau
            v += max(-2.0 * dt, min(1.5 * dt, tgt[1] * vmax - v))
            yaw += v / S.WHEELBASE * math.tan(delta) * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            t += dt
        c, s = math.cos(yaw), math.sin(yaw)
        wheels = [(fx, sy * S.CAR_W / 2) for fx in (0.0, S.WHEELBASE) for sy in (-1, 1)]
        off += any(not city.on_road(x + fx * c - ly * s, y + fx * s + ly * c) for fx, ly in wheels)
        n += 1
    turn = math.degrees(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
    return dict(turn=turn, off=off / max(1, n), seen=bool(nav.done), x=x, y=y,
                state='done' if nav.done else nav.state, done=nav.done)


CASES = [  # name, start (x, y, yaw) builder, cmd, expected heading change (deg; + = right turn)
    ('T junction, bottom road -> straight', 'bottom', 'straight', 0),
    ('T junction, bottom road -> left', 'bottom', 'left', -90),
    ('4-way, from the south -> straight', 'south', 'straight', 0),
    ('4-way, from the south -> left', 'south', 'left', -90),
    ('4-way, from the south -> right', 'south', 'right', 90),
]


def start(city, where):
    W = city.W
    if where == 'bottom':                    # bottom road heading east, T junction with the inner road ahead
        return city.x_roads[1] - 1.2, city.y_roads[2], 0.0
    if where == 'south':                     # inner vertical road heading north, 4-way junction ahead
        return city.x_roads[1], city.y_roads[2] - W / 2 - 0.25, -math.pi / 2
    raise ValueError(where)


def suite(save=None, lane_kw=None, vmax=0.6, quiet=False):
    city, good = City(), 0
    for name, where, cmd, want in CASES:
        r = drive(city, *start(city, where), cmd=cmd, save=save, lane_kw=lane_kw, vmax=vmax)
        ok = r['seen'] and r['state'] == 'done' and abs(r['turn'] - want) < 25 and r['off'] == 0
        good += ok
        if not quiet:
            print('%-40s %s  heading %+5.0f deg (want %+4d)  wheel-off %4.1f%%  junction seen=%s' % (
                name, 'PASS' if ok else 'FAIL', r['turn'], want, 100 * r['off'], r['seen']))
    if not quiet:
        print('%d / %d junction cases' % (good, len(CASES)))
    return good


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--save')
    ap.add_argument('--vmax', type=float, default=0.6)
    a = ap.parse_args()
    if a.save and not os.path.isdir(a.save):
        os.makedirs(a.save)
    suite(a.save, vmax=a.vmax)
