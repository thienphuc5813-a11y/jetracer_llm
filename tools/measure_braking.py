#!/usr/bin/env python
"""Estimate brake_decel, actuator dead time and stopping distance from braking trials.

Each trial is a CSV with header  t,pos  (seconds, metres), sampled >= 20 Hz:
  * pos = distance travelled along the track (e.g. from /odom, x), or
  * with --wall, pos = LiDAR distance to a wall straight ahead (decreasing as the car moves).
Run the car straight at a steady speed, set throttle to 0 at t_brake (note the time, e.g. log
a marker), let it stop. 3-5 trials per speed (0.5 and 0.8 m/s at least).

  python measure_braking.py --trial a.csv:2.0 --trial b.csv:2.1 [--wall] [--pipeline-p95 0.22]

(trial = file:t_brake). Prints per-trial numbers and a recommended brake_decel (worst trial
x safety factor) for config/params.yaml. If the car coasts (never reaches 20% of v0), decel is
reported from the slope that was observed and flagged: use reverse-throttle braking or a lower
crawl/Speed Track speed.
"""
from __future__ import division, print_function
import argparse
import csv


def load(path, wall):
    t, x = [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(float(row['t']))
            p = float(row['pos'])
            x.append(-p if wall else p)
    return t, x


def velocity(t, x, w=2):
    v = []
    n = len(t)
    for i in range(n):
        a, b = max(0, i - w), min(n - 1, i + w)
        v.append((x[b] - x[a]) / (t[b] - t[a]) if t[b] > t[a] else 0.0)
    return v


def analyse(t, x, t_brake):
    v = velocity(t, x)
    pre = [vi for ti, vi in zip(t, v) if t_brake - 0.3 <= ti <= t_brake]
    if not pre:
        raise ValueError('no samples in the 0.3 s before t_brake')
    v0 = sum(pre) / len(pre)
    if v0 <= 0.05:
        raise ValueError('speed before braking is ~0 (check sign / --wall)')
    post = [(ti, vi) for ti, vi in zip(t, v) if ti >= t_brake]
    dead = next((ti - t_brake for ti, vi in post if vi < 0.95 * v0), float('nan'))
    pts = [(ti, vi) for ti, vi in post if 0.2 * v0 <= vi <= 0.8 * v0]
    coasting = min(vi for _, vi in post) > 0.2 * v0 or len(pts) < 3
    if coasting:
        pts = [(ti, vi) for ti, vi in post if ti >= t_brake + (dead if dead == dead else 0.0)]
    n = len(pts)
    if n < 2:
        raise ValueError('not enough samples after braking')
    mt = sum(p[0] for p in pts) / n
    mv = sum(p[1] for p in pts) / n
    den = sum((p[0] - mt) ** 2 for p in pts)
    slope = sum((p[0] - mt) * (p[1] - mv) for p in pts) / den if den > 0 else 0.0
    decel = -slope
    t_stop = next((ti for ti, vi in post if vi < 0.03), None)
    x_at = lambda tt: x[min(range(len(t)), key=lambda i: abs(t[i] - tt))]
    dist = (x_at(t_stop) - x_at(t_brake)) if t_stop is not None else float('nan')
    return {'v0': v0, 'dead': dead, 'decel': decel, 'dist': dist, 'coasting': coasting}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trial', action='append', required=True, help='file.csv:t_brake')
    ap.add_argument('--wall', action='store_true')
    ap.add_argument('--safety', type=float, default=0.8, help='multiply worst decel by this')
    ap.add_argument('--pipeline-p95', type=float, default=None,
                    help='p95 of the perception->command loop (s), to size loop_budget')
    ap.add_argument('--control-period', type=float, default=0.1)
    a = ap.parse_args()
    res = []
    for spec in a.trial:
        path, tb = spec.rsplit(':', 1)
        r = analyse(*(load(path, a.wall) + (float(tb),)))
        res.append(r)
        print('%-24s v0=%.2f m/s  dead=%.2f s  decel=%.2f m/s^2  stop dist=%.2f m%s' % (
            path, r['v0'], r['dead'], r['decel'], r['dist'],
            '   [COASTS: weak braking]' if r['coasting'] else ''))
    worst = min(r['decel'] for r in res)
    known = [r['dead'] for r in res if r['dead'] == r['dead']]
    if not known or worst <= 0.05:
        raise SystemExit('the car does not brake in these trials (it coasts): do not use brake_decel from them')
    dead = max(known)
    print('\nbrake_decel  : %.2f   (worst %.2f x safety %.2f)' % (worst * a.safety, worst, a.safety))
    print('actuator dead: %.2f s (worst)' % dead)
    if a.pipeline_p95 is not None:
        need = a.pipeline_p95 + a.control_period + dead
        print('loop_budget >= %.2f s  (pipeline p95 %.2f + control period %.2f + dead time %.2f)%s' % (
            need, a.pipeline_p95, a.control_period, dead,
            '   <-- exceeds 0.30: raise loop_budget in params.yaml' if need > 0.30 else ''))
    else:
        print('loop_budget must cover pipeline p95 + control period + dead time (pass --pipeline-p95)')


if __name__ == '__main__':
    main()
