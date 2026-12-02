#!/usr/bin/env python3
"""Speed Track runner for the real car (Python 3.6, jetcam + NvidiaRacecar; LiDAR via scan_bridge_node.py).

Do NOT run together with slam.launch / gscam / the notebook: they fight for camera and motors.

  python3 tools/speed_track.py --dry-run --seconds 20 --record rec/dry   # wheels off / no motors
  python3 tools/speed_track.py --max-throttle 0.20 --record rec/run1     # drive
  python3 tools/speed_track.py --replay rec/run1/images --out dbg        # at home, no car needed
  (--replay also accepts the images/ folder written by the lab notebook)

Obstacles (needs the LiDAR driver + scripts/scan_bridge_node.py running in ROS terminals):
  python3 tools/speed_track.py --lidar-check                             # no motors: find yaw / flip
  python3 tools/speed_track.py --cam-fit --aset road_w=0.45 --aset cam_h=0.12   # car on a straight
  python3 tools/speed_track.py --lidar --aset road_w=0.45 --max-throttle 0.15 --record rec/run2

Stops the motor when: Ctrl+C, SIGTERM, any exception, no new frame for 0.25 s, or the main loop
stalls for 0.35 s. These are software checks only: keep a hand near the power switch.
Every run writes frames.csv (per-frame latency) and, with --record, images/ + labels.csv in a
format close to the lab notebook's, so the same data can train a network later.

Latency: starts when jetcam delivers the frame, so camera exposure + GStreamer buffering are NOT
included; measure those separately (film a millisecond clock) before quoting the 300 ms figure.
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import threading
import time
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')   # numpy crash workaround on Nano (as in the notebook)
import cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from jetracer_llm import lane as L
from jetracer_llm import avoid as A
from jetracer_llm import scanlink
from jetracer_llm.latency import percentile

FRAME_TIMEOUT, LOOP_TIMEOUT = 0.25, 0.35


class FrameSource(object):
    """Latest frame from jetcam, with arrival time. Old frames are dropped, never queued."""

    def __init__(self, width=224, height=224):
        from jetcam.csi_camera import CSICamera
        self.cond = threading.Condition()
        self.frame, self.t, self.seq = None, 0.0, 0
        self.cam = CSICamera(width=width, height=height, capture_width=1280, capture_height=720, capture_fps=30)
        self.cam.observe(self._on, names='value')
        self.cam.running = True

    def _on(self, change):
        now = time.monotonic()
        with self.cond:
            self.frame, self.t, self.seq = change['new'].copy(), now, self.seq + 1
            self.cond.notify()

    def get(self, last_seq, timeout):
        """(frame, t, seq) newer than last_seq, or None on timeout."""
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq > last_seq, timeout):
                return None
            return self.frame, self.t, self.seq

    def close(self):
        self.cam.running = False
        th = getattr(self.cam, 'thread', None)     # let the capture thread leave read() before release()
        if th is not None and th.is_alive():
            th.join(1.0)
        try:
            self.cam.cap.release()
        except Exception:
            pass


class Car(object):
    """NvidiaRacecar with the notebook's settings. steer: + = right."""

    def __init__(self, dry, steer_gain, steer_offset, steer_sign):
        self.dry, self.sign, self.car = dry, steer_sign, None
        # NvidiaRacecar sends gain * steering + offset to the servo, which raises outside [-1, 1]
        g, off = (steer_gain, steer_offset) if abs(steer_gain) > 1e-6 else (1.0, 0.0)
        ends = sorted(((-1.0 - off) / g, (1.0 - off) / g))
        self.lo, self.hi = max(-1.0, ends[0]) + 1e-6, min(1.0, ends[1]) - 1e-6
        self.lock = threading.Lock()
        self.dead = False
        if not dry:
            from jetracer.nvidia_racecar import NvidiaRacecar
            self.car = NvidiaRacecar()
            self.car.throttle = 0.0
            self.car.steering_motor.set_pulse_width_range(500, 2500)
            self.car.steering_gain = steer_gain
            self.car.steering_offset = steer_offset
            self.car.throttle_gain = 1.0          # --max-throttle is the only speed limit
            self.car.steering = 0.0

    def drive(self, steer, throttle):
        with self.lock:
            if self.dead:
                throttle = 0.0
            if self.car is not None:
                self.car.steering = max(self.lo, min(self.hi, self.sign * steer))
                self.car.throttle = max(0.0, min(1.0, throttle))

    def stop(self, for_good=False):
        with self.lock:
            self.dead = self.dead or for_good
            if self.car is not None:
                self.car.throttle = 0.0


class Watchdog(threading.Thread):
    def __init__(self, car):
        threading.Thread.__init__(self, daemon=True)
        self.car, self.beat, self.trips, self.on = car, time.monotonic(), 0, True

    def run(self):
        while self.on:
            if time.monotonic() - self.beat > LOOP_TIMEOUT:
                self.car.stop()
                self.trips += 1
            time.sleep(0.05)


class Recorder(object):
    """Saves images at `hz`; JPEG writing happens in its own thread, never in the control loop."""

    def __init__(self, root, hz):
        self.dir = os.path.join(root, 'images')
        os.makedirs(self.dir)                     # fails if it exists: never overwrite a run
        self.f = open(os.path.join(root, 'labels.csv'), 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['sample_index', 'elapsed_seconds', 'image_file', 'steering_normalized',
                         'throttle_normalized', 'lost'])
        self.period, self.next, self.n, self.dropped = 1.0 / hz, 0.0, 0, 0
        self.item, self.cond, self.on = None, threading.Condition(), True
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def offer(self, t, frame, r, throttle):
        if t < self.next:
            return
        self.next = t + self.period
        with self.cond:
            if self.item is not None:
                self.dropped += 1
            self.item = (t, frame, r['steer'], throttle, r['lost'])
            self.cond.notify()

    def _run(self):
        while True:
            with self.cond:
                self.cond.wait_for(lambda: self.item is not None or not self.on)
                it, self.item = self.item, None
            if it is None:
                return
            name = 'frame_%06d.jpg' % self.n
            cv2.imwrite(os.path.join(self.dir, name), it[1], [int(cv2.IMWRITE_JPEG_QUALITY), 90])
            self.w.writerow([self.n, '%.3f' % it[0], 'images/' + name, '%.4f' % it[2], '%.4f' % it[3], int(it[4])])
            self.n += 1

    def close(self):
        with self.cond:
            self.on = False
            self.cond.notify()
        self.th.join(2.0)
        self.f.close()


def throttle_of(frac, lo, hi):
    """0 stays 0; (0, 1] maps to (lo, hi], lo = throttle at which the motor just starts to turn"""
    return 0.0 if frac <= 0 else lo + min(1.0, frac) * (hi - lo)


def to_points(got, p):
    """Receiver.latest() -> (points, age, valid share) for Avoider.update, or None"""
    if got is None:
        return None
    s, age = got
    pts, share = A.scan_to_points(s['ranges'], s['angle_min'], s['angle_inc'], s['range_min'], s['range_max'], p)
    return pts, age, share


def lidar_check(a, akw):
    """Hold a box in front / right / behind / left of the car and read which sector reacts."""
    p, rx = A.params(**akw), scanlink.Receiver(a.port)
    t_end = time.monotonic() + (a.seconds or 1e9)
    try:
        while time.monotonic() < t_end:
            time.sleep(0.5)
            got = to_points(rx.latest(), p)
            if got is None:
                print('no scan yet: is scan_bridge_node.py running?')
                continue
            pts, age, share = got
            out = []
            for name, (ux, uy) in (('FRONT', (1, 0)), ('RIGHT', (0, 1)), ('BACK', (-1, 0)), ('LEFT', (0, -1))):
                x, y = pts[:, 0] - p['lidar_x'], pts[:, 1]
                r = [math.hypot(i, j) for i, j in zip(x, y) if i * ux + j * uy > 0.94 * math.hypot(i, j)]
                out.append('%s %s' % (name, '%.2f m' % min(r) if r else ' -  '))
            print('  '.join(out) + '   | scans %d, age %.0f ms, valid %.0f%%' % (rx.n, 1000 * age, 100 * share))
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()


def replay(a, kw):
    names = sorted(n for n in os.listdir(a.replay) if n.lower().endswith(('.jpg', '.png')))
    if not names:
        raise SystemExit('no images in ' + a.replay)
    os.makedirs(a.out, exist_ok=True)
    lf, lost, ms = L.LaneFollower(**kw), 0, []
    for k, n in enumerate(names):
        img = cv2.imread(os.path.join(a.replay, n))
        if img is None:
            print('unreadable:', n)
            continue
        t0 = time.perf_counter()
        r = lf.update(img, k * 0.1)
        ms.append(1000 * (time.perf_counter() - t0))
        lost += r['lost']
        cv2.imwrite(os.path.join(a.out, os.path.splitext(n)[0] + '.png'), L.overlay(img, r))
    print('%d images, lane lost in %d (%.1f%%), %.1f ms/frame (p95 %.1f) on THIS machine; pictures in %s' % (
        len(ms), lost, 100.0 * lost / max(1, len(ms)), sum(ms) / max(1, len(ms)), percentile(ms, 95), a.out))


def drive(a, kw, akw, source=None, car=None):
    src = None
    stop = threading.Event()
    rec = wd = rx = av = slog = None
    o, last_scan = dict(steer=None, scale=1.0, stop=False, why='-'), 0
    frac = 0.0
    rows, seq, timeouts, over, gated = [], 0, 0, 0, 0
    run_dir = a.record or os.path.join('runs', time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(run_dir, exist_ok=True)
    started, summary = False, None
    try:
        car = car or Car(a.dry_run or a.cam_fit, a.steer_gain, a.steer_offset, a.steer_sign)
        src = source or FrameSource()
        lf = L.LaneFollower(**kw)
        if a.lidar:
            av, rx = A.Avoider(**akw), scanlink.Receiver(a.port)
        frames = []
        while len(frames) < 10 and not stop.is_set():          # let auto-exposure settle, then learn
            g = src.get(seq, 3.0)
            if g is None:
                raise RuntimeError('camera delivers no frames')
            seq = g[2]
            if seq > 15:
                frames.append(g[0])
        road = lf.learn_road(frames)
        print('road colour (Lab): %s' % road.round(0))
        if road[0] > 130:
            print('WARNING: the learnt road is bright (L %.0f > 130) for a black road: is the car standing on a '
                  'reflection or the border? Move it and restart.' % road[0])
        r = lf.update(frames[-1], time.monotonic())
        cv2.imwrite(os.path.join(run_dir, 'start_check.png'), L.overlay(frames[-1], r))
        print('visible road %.0f%%, lost=%s, steer=%.2f  (see %s/start_check.png)' % (
            100 * r['visible'], r['lost'], r['steer'], run_dir))
        if a.cam_fit:
            fit = A.fit_camera(r['trace'], lf.p['size'], A.params(**akw))
            if fit is None:
                print('cam-fit FAILED: both borders must be visible; stand on the middle of a straight')
            else:
                print('cam-fit: --aset cam_pitch_deg=%.1f --aset cam_hfov_deg=%.1f   (rms %.2f px; above ~1.5 px '
                      'check road_w / cam_h and that the car is parallel to the road)' % fit)
            return fit
        if r['lost']:
            raise RuntimeError('no lane in the start picture: check start_check.png before driving')
        if abs(r['steer']) > 0.5:
            print('WARNING: steer %.2f in the start picture. On a straight it should be near 0: the green road area '
                  'is probably wrong (reflection / border taken as road, see start_check.png) or the car stands '
                  'crooked. Fix that before driving.' % r['steer'])
            if a.yes and not a.dry_run:
                raise RuntimeError('start steer %.2f with --yes: refusing to drive blind' % r['steer'])
        if a.lidar:
            got = to_points(rx.latest(), av.p)
            if got is None or got[1] > av.p['max_age']:
                raise RuntimeError('--lidar given but no fresh scan arrives: check LiDAR driver and scan_bridge_node.py')
            print('LiDAR ok: age %.0f ms, %d points, valid %.0f%%' % (1000 * got[1], len(got[0]), 100 * got[2]))
            slog = open(os.path.join(run_dir, 'scans.jsonl'), 'w')
        if not a.yes:
            input('Press Enter to START (Ctrl+C to abort): ')
        for s in (signal.SIGINT, signal.SIGTERM):              # after input(), so Ctrl+C there aborts
            signal.signal(s, lambda *_: stop.set())
        if a.record:
            rec = Recorder(run_dir, a.record_hz)
        lf.reset_control()
        wd = Watchdog(car)
        wd.start()
        t_start, started = time.monotonic(), True
        while not stop.is_set() and (a.seconds <= 0 or time.monotonic() - t_start < a.seconds):
            wd.beat = time.monotonic()
            g = src.get(seq, FRAME_TIMEOUT)
            if g is None:
                car.stop()
                timeouts += 1
                continue
            frame, t_cap, seq = g
            t0 = time.monotonic()
            r = lf.update(frame, t_cap)
            if av is not None:
                got = rx.latest()
                scan = to_points(got, av.p)
                o = av.update(scan, r, t0, frac)
                if o['steer'] is not None:
                    r['steer'] = lf.steer = o['steer']      # bumpless return to lane following
                if slog is not None and got is not None and got[0]['seq'] != last_scan:
                    last_scan = got[0]['seq']
                    slog.write(json.dumps(dict(t=round(t0 - t_start, 3), age=round(got[1], 3), why=o['why'],
                                               angle_min=got[0]['angle_min'], angle_inc=got[0]['angle_inc'],
                                               ranges=[round(z, 3) if z < 1e3 else None for z in got[0]['ranges']])) + '\n')
            t1 = time.monotonic()
            want = frac = lf.ramp(r['throttle'] * o['scale'], t_cap)   # soft start / gentle speed-up
            if av is not None:
                frac = av.gate(scan, r['steer'], want)      # verifier: the last word on speed
                if frac < want:
                    o = dict(o, why=o['why'] + ' | verifier %s' % ('STOP' if frac <= 0 else 'slower'))
                    gated += 1
            lf.applied(frac)
            thr = throttle_of(frac, a.min_throttle, a.max_throttle)
            car.drive(r['steer'], thr)
            t2 = time.monotonic()
            wd.beat = t2
            over += (t2 - t_cap) > 0.300
            rows.append((seq, t_cap - t_start, t0 - t_cap, t1 - t0, t2 - t1, t2 - t_cap,
                         r['steer'], thr, r['err'], r['visible'], int(r['lost']), o['why']))
            if rec is not None:
                rec.offer(t_cap - t_start, frame, r, thr)
    finally:
        if car is not None:
            car.stop(for_good=True)
        if wd is not None:
            wd.on = False
        if rec is not None:
            rec.close()
        if rx is not None:
            rx.close()
        if slog is not None:
            slog.close()
        if started:                                # also after an exception: the log must survive
            summary = write_logs(run_dir, rows, a, kw, akw, timeouts, wd, over, rec, gated)
        if src is not None:
            src.close()
        if car is not None:
            car.stop(for_good=True)
    return summary


def write_logs(run_dir, rows, a, kw, akw, timeouts, wd, over, rec, gated):
    with open(os.path.join(run_dir, 'frames.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seq', 't', 'wait', 'lane', 'cmd', 'total', 'steer', 'throttle', 'err', 'visible', 'lost', 'avoid'])
        for q in rows:
            w.writerow([q[0]] + ['%.5f' % z for z in q[1:10]] + [q[10], q[11]])
    tot = [1000 * q[5] for q in rows]
    s = dict(frames=len(rows), lost=sum(q[10] for q in rows), frame_timeouts=timeouts,
             watchdog_trips=wd.trips if wd else 0, over_300ms=over, lane=kw, avoid=akw if a.lidar else None, max_throttle=a.max_throttle,
             min_throttle=a.min_throttle, verifier_interventions=gated,
             latency_ms=dict(mean=sum(tot) / len(tot), p95=percentile(tot, 95), max=max(tot)) if tot else None,
             fps=(len(rows) - 1) / (rows[-1][1] - rows[0][1]) if len(rows) > 1 else None,
             images=rec.n if rec else 0)
    with open(os.path.join(run_dir, 'summary.json'), 'w') as f:
        json.dump(s, f, indent=1)
    print(json.dumps(s, indent=1))
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--max-throttle', type=float, default=0.15, help='0..1; start low')
    ap.add_argument('--min-throttle', type=float, default=0.0, help='throttle at which the car just starts to move (MEASURE)')
    ap.add_argument('--seconds', type=float, default=0, help='0 = until Ctrl+C')
    ap.add_argument('--dry-run', action='store_true', help='camera only, motors never touched')
    ap.add_argument('--yes', action='store_true', help='do not wait for Enter')
    ap.add_argument('--record', metavar='DIR')
    ap.add_argument('--record-hz', type=float, default=8)
    ap.add_argument('--steer-gain', type=float, default=-1.0)
    ap.add_argument('--steer-offset', type=float, default=0.0)
    ap.add_argument('--steer-sign', type=int, default=1, choices=[-1, 1], help='-1 if it steers the wrong way')
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE', help='lane parameter, e.g. kp=2.0')
    ap.add_argument('--lidar', action='store_true', help='obstacle avoidance on')
    ap.add_argument('--lidar-check', action='store_true', help='print sector distances, no motors, no camera')
    ap.add_argument('--cam-fit', action='store_true', help='estimate camera pitch and field of view, no motors')
    ap.add_argument('--port', type=int, default=scanlink.PORT)
    ap.add_argument('--aset', action='append', default=[], metavar='KEY=VALUE', help='avoid parameter, e.g. road_w=0.45')
    ap.add_argument('--replay', metavar='IMAGE_DIR')
    ap.add_argument('--out', default='lane_dbg')
    a = ap.parse_args(argv)
    if not 0.0 < a.max_throttle <= 1.0:
        ap.error('--max-throttle must be in (0, 1]')
    if not 0.0 <= a.min_throttle < a.max_throttle:
        ap.error('--min-throttle must be >= 0 and below --max-throttle')
    def parse(items):
        d = {}
        for s in items:
            k, sep, v = s.partition('=')
            if not sep:
                ap.error('--set / --aset need KEY=VALUE')
            d[k] = json.loads(v)
        return d
    kw, akw = parse(a.set), parse(a.aset)
    L.params(**kw)                                # unknown names fail here, before the car moves
    A.params(**akw)
    if a.lidar_check:
        return lidar_check(a, akw)
    return replay(a, kw) if a.replay else drive(a, kw, akw)


if __name__ == '__main__':
    main()
