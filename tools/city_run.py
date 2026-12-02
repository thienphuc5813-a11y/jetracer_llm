#!/usr/bin/env python3
"""Smart City runner (final round): lane + junctions + signs/lights + LiDAR avoidance + verifier.

    # camera only, no model yet: lane following + junctions (all straight unless --route)
    env -u PYTHONPATH python3 tools/city_run.py --max-throttle 0.15 --seconds 60 --record rec/c1
    # with the detector (engine built ON the car) and LiDAR (driver + scan_bridge_node.py running)
    env -u PYTHONPATH python3 tools/city_run.py --signs signs.engine --lidar --max-throttle 0.15 \
        --seconds 230 --record rec/c2 --aset v_full=0.5 --jset v_full=0.5

Parameters: --set (lane.py), --aset (avoid.py), --bset (behavior.Behavior), --jset (behavior.Junctions).
These are the knobs to change in the 5 minutes after the scenario draw - code and model stay fixed.
--route left,straight,right : fallback plan for the next junctions when no turn sign is read.

Log (rec dir): frames.csv (every frame: camera stamp, lane, mode, behaviour state, detections,
avoid/verifier reason, command), detections.jsonl (every detector result with its frame stamp),
scans.jsonl (every LiDAR scan used, with its age), events.csv (behaviour decisions), summary.json.
Together they show that camera and LiDAR data were used for each decision (rules 8.6 e).
"""
import argparse
import csv
import json
import os
import signal
import sys
import threading
import time
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')
import cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)
from jetracer_llm import lane as L
from jetracer_llm import avoid as A
from jetracer_llm import behavior as B
from jetracer_llm import scanlink
import speed_track as ST


def parse_kv(items, ap):
    d = {}
    for s in items:
        k, sep, v = s.partition('=')
        if not sep:
            ap.error('KEY=VALUE expected, got %r' % s)
        d[k] = json.loads(v)
    return d


def run(a, kw, akw, bkw, jkw, source=None, car=None, detector=None):
    stop = threading.Event()
    src = rec = wd = rx = av = det = None
    files, started, summary = {}, False, None
    rows, seq, frac, steer, last_scan, last_det = [], 0, 0.0, 0.0, 0, None
    run_dir = a.record or os.path.join('runs', 'city_' + time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(run_dir, exist_ok=True)
    try:
        car = car or ST.Car(a.dry_run, a.steer_gain, a.steer_offset, a.steer_sign)
        src = source or ST.FrameSource(a.width, a.height)
        lf = L.LaneFollower(**kw)
        nav = B.Junctions(**jkw)
        beh = B.Behavior(nav, img_h=a.height, **bkw)
        for cmd in (a.route.split(',') if a.route else []):
            nav.queue.append(cmd.strip())
        if a.signs or detector is not None:
            from jetracer_llm import signs as G
            det = G.AsyncDetector(detector or G.Detector(a.signs, imgsz=a.imgsz, conf=a.conf, undistort=a.undistort))
        if a.lidar:
            av, rx = A.Avoider(**akw), scanlink.Receiver(a.port)
        frames = []
        while len(frames) < 10:
            g = src.get(seq, 3.0)
            if g is None:
                raise RuntimeError('camera delivers no frames')
            seq = g[2]
            if seq > 15:
                frames.append(g[0])
        print('road colour (Lab): %s' % lf.learn_road(frames).round(0))
        r = lf.update(frames[-1], time.monotonic())
        cv2.imwrite(os.path.join(run_dir, 'start_check.png'), L.overlay(frames[-1], r))
        print('visible road %.0f%%, lost=%s, steer=%.2f' % (100 * r['visible'], r['lost'], r['steer']))
        if r['lost']:
            raise RuntimeError('no lane in the start picture: check start_check.png')
        if det is not None:                                    # warm up: first TensorRT call is slow
            det.submit(frames[-1], time.monotonic())
            t_w = time.monotonic()
            while det.latest() is None and time.monotonic() - t_w < 20:
                time.sleep(0.05)
            res = det.latest()
            if res is None or (res[0] and res[0][0].get('name') == 'ERROR'):
                raise RuntimeError('detector does not run: %s' % (res[0][0].get('error') if res else 'timeout'))
            print('detector ok (%s): %.0f ms, %d objects in the start picture' % (
                getattr(det.det, 'kind', '?'), 1000 * res[2], len(res[0])))
        if a.lidar:
            got = ST.to_points(rx.latest(), av.p)
            if got is None or got[1] > av.p['max_age']:
                raise RuntimeError('--lidar given but no fresh scan: LiDAR driver + scan_bridge_node.py running?')
            print('LiDAR ok: age %.0f ms, %d points' % (1000 * got[1], len(got[0])))
        for name in ('detections.jsonl', 'scans.jsonl'):
            files[name] = open(os.path.join(run_dir, name), 'w')
        if not a.yes:
            input('Press Enter to START (Ctrl+C to abort): ')
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, lambda *_: stop.set())
        if a.record:
            rec = ST.Recorder(run_dir, a.record_hz)
        lf.reset_control()
        wd = ST.Watchdog(car)
        wd.start()
        t_start, started = time.monotonic(), True
        o = dict(steer=None, scale=1.0, stop=False, why='-')
        while not stop.is_set() and (a.seconds <= 0 or time.monotonic() - t_start < a.seconds):
            wd.beat = time.monotonic()
            g = src.get(seq, ST.FRAME_TIMEOUT)
            if g is None:
                car.stop()
                continue
            frame, t_cap, seq = g
            t0 = time.monotonic()
            r = lf.update(frame, t_cap)
            d = None
            if det is not None:
                det.submit(frame, t_cap)
                d = det.latest()
                if d is not None and d[1] != last_det:
                    last_det = d[1]
                    files['detections.jsonl'].write(json.dumps(dict(
                        t=round(t0 - t_start, 3), frame_t=round(d[1] - t_start, 3), ms=round(1000 * d[2], 1),
                        det=[dict(n=x['name'], s=round(x['score'], 2), b=[round(v) for v in x['box']]) for x in d[0]])) + '\n')
            ob = beh.update(t0, r, d)
            scan = None
            if av is not None:
                got = rx.latest()
                scan = ST.to_points(got, av.p)
                o = av.update(scan, r, t0, frac)
                if o['steer'] is not None:
                    r['steer'] = lf.steer = o['steer']
                if got is not None and got[0]['seq'] != last_scan:
                    last_scan = got[0]['seq']
                    files['scans.jsonl'].write(json.dumps(dict(
                        t=round(t0 - t_start, 3), age=round(got[1], 3), why=o['why'], angle_min=got[0]['angle_min'],
                        angle_inc=got[0]['angle_inc'],
                        ranges=[round(z, 3) if z < 1e3 else None for z in got[0]['ranges']])) + '\n')
            want = lf.ramp(r['throttle'] * o['scale'] * ob['scale'], t_cap)
            frac = want
            if av is not None:
                frac = av.gate(scan, r['steer'], want)
            lf.applied(frac)
            steer = r['steer']
            thr = ST.throttle_of(frac, a.min_throttle, a.max_throttle)
            car.drive(steer, thr)
            mode = nav.update(t0, r, frac, steer)              # lane mode for the next frame
            lf.mode = mode
            t2 = time.monotonic()
            wd.beat = t2
            names = ' '.join(sorted(set(x['name'] for x in d[0]))) if d else ''
            rows.append((seq, round(t_cap - t_start, 4), round(t2 - t_cap, 4), round(steer, 3), round(thr, 3),
                         int(r['lost']), round(r.get('junction', 0), 2), round(r.get('junction_near', 0), 2),
                         '' if r.get('stop_line') is None else round(r['stop_line'], 3), mode, nav.state, ob['why'],
                         names, '' if d is None else round(d[1] - t_start, 3), o['why'] + (' | verifier' if frac < want else '')))
            if rec is not None:
                rec.offer(t_cap - t_start, frame, r, thr)
    finally:
        if car is not None:
            car.stop(for_good=True)
        if wd is not None:
            wd.on = False
        for x in (rec, rx, det):
            if x is not None:
                x.close()
        for f in files.values():
            f.close()
        if started:
            summary = write_logs(run_dir, rows, beh, nav, a, kw, akw, bkw, jkw, wd)
        if src is not None:
            src.close()
    return summary


def write_logs(run_dir, rows, beh, nav, a, kw, akw, bkw, jkw, wd):
    with open(os.path.join(run_dir, 'frames.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seq', 't', 'latency', 'steer', 'throttle', 'lost', 'junction', 'junction_near', 'stop_line',
                    'mode', 'nav', 'behaviour', 'detections', 'det_frame_t', 'avoid'])
        w.writerows(rows)
    with open(os.path.join(run_dir, 'events.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'event'])
        w.writerows([(round(t, 3), e) for t, e in beh.events] + [(round(t, 3), 'junction ' + c) for t, c in nav.done])
    lat = sorted(1000 * q[2] for q in rows)
    s = dict(frames=len(rows), lost=sum(q[5] for q in rows), junctions=[c for _, c in nav.done],
             events=len(beh.events), watchdog_trips=wd.trips if wd else 0,
             latency_ms=dict(p50=lat[len(lat) // 2], p95=lat[int(0.95 * (len(lat) - 1))], max=lat[-1]) if lat else None,
             lane=kw, avoid=akw if a.lidar else None, behaviour=bkw, junction=jkw, signs=a.signs,
             max_throttle=a.max_throttle, min_throttle=a.min_throttle)
    with open(os.path.join(run_dir, 'summary.json'), 'w') as f:
        json.dump(s, f, indent=1)
    print(json.dumps(s, indent=1))
    return s


def main(argv=None, source=None, car=None, detector=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--max-throttle', type=float, default=0.15)
    ap.add_argument('--min-throttle', type=float, default=0.0)
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--dry-run', action='store_true', help='motors never touched')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--record', metavar='DIR')
    ap.add_argument('--record-hz', type=float, default=4)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=360)
    ap.add_argument('--steer-gain', type=float, default=-1.0)
    ap.add_argument('--steer-offset', type=float, default=0.0)
    ap.add_argument('--steer-sign', type=int, default=1, choices=[-1, 1])
    ap.add_argument('--signs', metavar='MODEL', help='.engine (TensorRT, built on this car) or .onnx')
    ap.add_argument('--imgsz', type=int, default=320)
    ap.add_argument('--conf', type=float, default=0.4)
    ap.add_argument('--undistort', metavar='NPZ', help='remap_balance_*.npz from tools/calib_fisheye.py')
    ap.add_argument('--lidar', action='store_true')
    ap.add_argument('--port', type=int, default=scanlink.PORT)
    ap.add_argument('--route', help='fallback turns for the next junctions, e.g. left,straight,right')
    for opt in ('--set', '--aset', '--bset', '--jset'):
        ap.add_argument(opt, action='append', default=[], metavar='KEY=VALUE')
    a = ap.parse_args(argv)
    if not 0.0 < a.max_throttle <= 1.0 or not 0.0 <= a.min_throttle < a.max_throttle:
        ap.error('need 0 <= --min-throttle < --max-throttle <= 1')
    kw, akw, bkw, jkw = (parse_kv(x, ap) for x in (a.set, a.aset, a.bset, a.jset))
    L.params(**kw), A.params(**akw), B.bparams(**bkw), B.jparams(**jkw)       # unknown names fail before moving
    for c in (a.route.split(',') if a.route else []):
        if c.strip() not in ('left', 'right', 'straight'):
            ap.error('--route takes left / right / straight')
    return run(a, kw, akw, bkw, jkw, source, car, detector)


if __name__ == '__main__':
    main()
