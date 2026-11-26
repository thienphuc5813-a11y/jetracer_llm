"""Corridor geometry and verifier V(c) = free_LiDAR(C(c)) AND free_cam(C(c)).

Pure Python (no numpy, no ROS) so it runs on Python 2.7 / 3 and is unit-testable.
Vehicle frame: x forward, y left, origin at the REAR AXLE.
A command is c = (v, delta): speed [m/s] (negative = reverse) and steering angle [rad] (+ = left).
d_stop is measured from the bumper that leads the motion, so the corridor is
d_stop + front_offset (forward) or d_stop + rear_offset (reverse) long.

Per control cycle:   ver.begin(...sensor data...)      once
                     ver.check(cmd, key)               once per candidate behaviour
or ver.verify(cmd, ...) when there is only one candidate. The hysteresis is kept per key, so a
rejected behaviour does not block the next one (Section IV-C of the proposal).
"""
from __future__ import division
import math
from collections import namedtuple

Params = namedtuple('Params', [
    'wheelbase', 'width', 'lateral_margin', 'brake_decel', 'safety_margin',
    'loop_budget', 'lidar_offset_x', 'min_returns', 'clear_frames',
    'crawl_speed', 'cam_max_range', 'front_offset',
    'cam_bad_policy', 'cam_blind_range', 'latch_frames',
    'rear_offset', 'lidar_yaw', 'lidar_flip', 'react_time', 'match_dist'])

DEFAULT = Params(wheelbase=0.17, width=0.20, lateral_margin=0.05,
                 brake_decel=1.5, safety_margin=0.10, loop_budget=0.30,
                 lidar_offset_x=0.10, min_returns=2, clear_frames=3,
                 crawl_speed=0.3, cam_max_range=2.0, front_offset=0.25,
                 cam_bad_policy='crawl', cam_blind_range=0.45, latch_frames=0,
                 rear_offset=0.06, lidar_yaw=0.0, lidar_flip=False,
                 react_time=0.20,      # control period + actuator delay, added to the data age
                 match_dist=0.25)      # a candidate within this of the previous one is the same obstacle

FULL, LIDAR_ONLY, CAMERA_ONLY, NONE = 'FULL', 'LIDAR_ONLY', 'CAMERA_ONLY', 'NONE'

Verdict = namedtuple('Verdict', ['accept', 'cmd', 'mode', 'reason'])


def _finite(*xs):
    return all(x == x and abs(x) != float('inf') for x in xs)


def make_params(values):
    """Params from a dict; unknown keys and impossible values raise ValueError."""
    d = DEFAULT._asdict()
    bad = sorted(set(values) - set(d))
    if bad:
        raise ValueError('unknown verifier parameter(s): ' + ', '.join(bad))
    d.update(values)
    for k in ('wheelbase', 'width', 'brake_decel', 'loop_budget', 'crawl_speed', 'cam_max_range', 'match_dist'):
        if not (_finite(d[k]) and d[k] > 0):
            raise ValueError('%s must be > 0, got %r' % (k, d[k]))
    for k in ('lateral_margin', 'safety_margin', 'front_offset', 'rear_offset', 'cam_blind_range',
              'react_time', 'latch_frames'):
        if not (_finite(d[k]) and d[k] >= 0):
            raise ValueError('%s must be >= 0, got %r' % (k, d[k]))
    for k in ('min_returns', 'clear_frames'):
        if int(d[k]) != d[k] or d[k] < 1:
            raise ValueError('%s must be an integer >= 1, got %r' % (k, d[k]))
    if not _finite(d['lidar_offset_x'], d['lidar_yaw']):
        raise ValueError('lidar_offset_x / lidar_yaw must be finite')
    if d['cam_bad_policy'] not in ('crawl', 'stop'):
        raise ValueError("cam_bad_policy must be 'crawl' or 'stop', got %r" % (d['cam_bad_policy'],))
    return Params(**d)


def stop_distance(v, p, latency=None):
    """d_stop = v*L + v^2/(2 a_b) + d_m  (Eq. 4 in the proposal), from the leading bumper.
    L = loop_budget, or a larger latency when the sensor data are older than the budget allows."""
    v = abs(v)
    L = p.loop_budget if latency is None else max(p.loop_budget, latency)
    return v * L + v * v / (2.0 * p.brake_decel) + p.safety_margin


def max_speed_for_range(free_range, p):
    """Largest v with stop_distance(v) <= free_range (0 if none)."""
    if free_range <= p.safety_margin:
        return 0.0
    a, L, c = p.brake_decel, p.loop_budget, p.safety_margin - free_range
    # v^2/(2a) + L v + c = 0  ->  v = a * (-L + sqrt(L^2 - 2c/a))
    return max(0.0, a * (-L + math.sqrt(L * L - 2.0 * c / a)))


def in_band(x, y, delta, length, reverse, p):
    """True if (x, y) lies in the area swept by the body along `length` metres of the arc."""
    if reverse:
        x = -x                                # the same circle is driven in the other direction
    nose = p.rear_offset if reverse else p.front_offset
    hw = p.width / 2.0 + p.lateral_margin
    k = math.tan(delta) / p.wheelbase
    if abs(k) < 1e-6:
        return 0.0 <= x <= length and abs(y) <= hw
    R = 1.0 / k                               # signed; centre at (0, R)
    radial = math.hypot(x, y - R)
    # the outer corner of the overhang sweeps wider than the rear axle
    outer = math.hypot(abs(R) + p.width / 2.0, nose) + p.lateral_margin
    if radial < abs(R) - hw or radial > max(abs(R) + hw, outer):
        return False
    sgn = 1.0 if R > 0 else -1.0
    swept = math.atan2(x, sgn * (R - y))      # angle travelled along the arc
    return 0.0 <= swept <= math.pi and swept * abs(R) <= length


def in_corridor(x, y, cmd, p, latency=None):
    """True if point (x, y) (rear-axle frame) lies in the corridor swept by cmd."""
    v, delta = cmd
    nose = p.rear_offset if v < 0 else p.front_offset
    return in_band(x, y, delta, stop_distance(v, p, latency) + nose, v < 0, p)


def lidar_points(ranges, angle_min, angle_inc, range_min, range_max, p):
    pts = []
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max):          # also drops NaN / inf
            continue
        a = angle_min + i * angle_inc
        a = (-a if p.lidar_flip else a) + p.lidar_yaw
        pts.append((p.lidar_offset_x + r * math.cos(a), r * math.sin(a)))
    return pts


def lidar_free(points, cmd, p, latency=None):
    n = sum(1 for (x, y) in points if in_corridor(x, y, cmd, p, latency))
    return n < p.min_returns


def camera_free(footprints, cmd, p, latency=None):
    """footprints: ground-contact points (x, y) of low-obstacle candidates."""
    return not any(in_corridor(x, y, cmd, p, latency) for (x, y) in footprints)


def camera_free_range(footprints, cmd, p):
    """Distance (from rear axle) to the nearest candidate within cam_max_range along cmd's
    steering; cam_max_range if there is none."""
    near = [math.hypot(x, y) for (x, y) in footprints
            if in_band(x, y, cmd[1], p.cam_max_range, False, p)]
    return min([p.cam_max_range] + near)


class Verifier(object):
    """Stateful verifier.

    Memory beyond the per-frame check:
    * hysteresis, per behaviour key: after a rejection, clear_frames consecutive clear SENSOR
      frames are needed (pass frame_id; without it every call counts as a new frame);
    * blind-zone latch: a camera candidate that blocked a command and then VANISHES while it was
      last seen closer than cam_blind_range has probably only left the field of view. Its position
      is remembered, moved with the car's accepted motion (pass dt), and keeps blocking the
      commands whose corridor contains it - not the ones that steer around it or back away. It is
      dropped when it is behind the car, by release_latch() (topic /verifier_reset), or after
      latch_frames frames if latch_frames > 0.
    """

    def __init__(self, params=DEFAULT):
        self.p = params
        self._state = {}            # key -> [blocked, clear count, last frame id]
        self._seen = None           # last camera candidate that blocked a command: (x, y)
        self._latch = None          # remembered obstacle (x, y)
        self._latch_age = 0
        self._last = (0.0, 0.0)     # last accepted command
        self._in = None
        self._auto = 0

    # ---------- latch ----------
    def release_latch(self):
        self._latch, self._latch_age, self._seen = None, 0, None
        for s in self._state.values():          # still need clear_frames clean frames
            s[0], s[1] = True, 0

    @property
    def latched(self):
        return self._latch is not None

    def _move(self, pt, dt):
        v, delta = self._last
        d = v * dt
        th = d * math.tan(delta) / self.p.wheelbase
        x, y = pt[0] - d * math.cos(th / 2), pt[1] - d * math.sin(th / 2)
        c, s = math.cos(th), math.sin(th)
        return (x * c + y * s, -x * s + y * c)

    def _update_latch(self, cam_ok, foot, dt):
        p = self.p
        if dt > 0:
            self._latch = self._move(self._latch, dt) if self._latch else None
            self._seen = self._move(self._seen, dt) if self._seen else None
        if self._seen is not None:
            near = None
            if cam_ok:
                d = [(math.hypot(x - self._seen[0], y - self._seen[1]), (x, y)) for (x, y) in foot]
                near = min(d)[1] if d and min(d)[0] <= p.match_dist else None
            if near is not None:
                self._seen = near                     # still visible: nothing to remember
            elif math.hypot(*self._seen) <= p.cam_blind_range:
                self._latch, self._latch_age, self._seen = self._seen, 0, None
            elif cam_ok:
                self._seen = None                     # vanished far away: it is really gone
        if self._latch is not None:
            self._latch_age += 1
            if (p.latch_frames > 0 and self._latch_age >= p.latch_frames) or self._latch[0] < -p.rear_offset:
                self.release_latch()

    # ---------- one control cycle ----------
    def begin(self, lidar_ok, cam_ok, lidar_pts, cam_footprints, frame_id=None, data_age=0.0, dt=0.0):
        foot = list(cam_footprints)
        if any(not _finite(x, y) for (x, y) in foot):
            cam_ok, foot = False, []                  # a detector that outputs NaN is not trusted
        pts = [q for q in lidar_pts if _finite(*q)]
        if frame_id is None:
            self._auto += 1
            frame_id = ('auto', self._auto)
        self._update_latch(cam_ok, foot, dt)
        latency = max(0.0, data_age) + self.p.react_time
        self._in = (bool(lidar_ok), bool(cam_ok), pts, foot, frame_id, latency)

    def _hysteresis(self, key, passed, frame_id):
        s = self._state.setdefault(key, [False, 0, None])
        new, s[2] = frame_id != s[2], frame_id
        if not passed:
            s[0], s[1] = True, 0
            return False
        if s[0]:
            if new:
                s[1] += 1
            if s[1] < self.p.clear_frames:
                return False
            s[0] = False
        return True

    def _judge(self, cmd):
        """(ok, command to execute, mode, reason) without memory of earlier frames"""
        p = self.p
        lidar_ok, cam_ok, pts, foot, _, lat = self._in
        v, delta = cmd
        stop = (0.0, delta if _finite(delta) else 0.0)
        mode = FULL if lidar_ok and cam_ok else LIDAR_ONLY if lidar_ok else CAMERA_ONLY if cam_ok else NONE
        if not _finite(v, delta) or abs(delta) >= math.pi / 2:
            return False, stop, mode, 'invalid command'
        if v == 0.0:
            return True, cmd, mode, 'stopped'         # standing still is always allowed
        if self._latch is not None and in_corridor(self._latch[0], self._latch[1], cmd, p, lat):
            return False, stop, mode, 'latched: obstacle lost near/inside camera blind zone'
        if mode == NONE:
            return False, stop, NONE, 'both sensors unhealthy'
        if v < 0:                                     # no camera looks backwards
            if not lidar_ok:
                return False, stop, mode, 'reverse without LiDAR'
            out = (max(v, -p.crawl_speed), delta) if mode == LIDAR_ONLY else cmd
            ok = lidar_free(pts, out, p, lat)
            return ok, out if ok else stop, mode, 'ok (reverse)' if ok else 'reverse corridor occupied'
        if mode == FULL:
            ok = lidar_free(pts, cmd, p, lat) and camera_free(foot, cmd, p, lat)
            return ok, cmd if ok else stop, mode, 'ok' if ok else 'corridor occupied'
        if mode == LIDAR_ONLY:
            if p.cam_bad_policy == 'stop':
                return False, stop, mode, 'camera unhealthy (policy: stop)'
            out = (min(v, p.crawl_speed), delta)
            ok = lidar_free(pts, out, p, lat)
            return ok, out if ok else stop, mode, \
                'lidar-only: speed capped' if ok else 'lidar-only: corridor occupied'
        rng = camera_free_range(foot, cmd, p)
        out = (min(v, max_speed_for_range(rng - p.front_offset, p)), delta)
        ok = out[0] > 0.0 and camera_free(foot, out, p, lat)
        return ok, out if ok else stop, mode, 'camera-only: speed capped' if ok else 'camera-only: no free range'

    def check(self, cmd, key='default'):
        """Judge one candidate with the data of the last begin(). On rejection cmd is a stop."""
        if self._in is None:
            return Verdict(False, (0.0, 0.0), NONE, 'no sensor data yet')
        ok, out, mode, why = self._judge(cmd)
        if not ok and mode in (FULL, CAMERA_ONLY) and not why.startswith('latched'):
            hit = [q for q in self._in[3] if in_corridor(q[0], q[1], cmd, self.p, self._in[5])]
            if hit:
                self._seen = min(hit, key=lambda q: math.hypot(*q))
        if why == 'stopped':
            passed = True                             # no evidence about the road: keep the hysteresis
        else:
            passed = self._hysteresis(key, ok, self._in[4])
        if ok and not passed:
            out, why = (0.0, cmd[1]), 'recovering after rejection'
        self._last = out
        return Verdict(passed, out, mode, why)

    def verify(self, cmd, lidar_ok, cam_ok, lidar_pts, cam_footprints, frame_id=None, data_age=0.0, dt=0.0,
               key='default'):
        """begin() + check() for a single candidate."""
        self.begin(lidar_ok, cam_ok, lidar_pts, cam_footprints, frame_id, data_age, dt)
        return self.check(cmd, key)

    def fastest_free(self, cmd, steps=(1.0, 0.8, 0.6, 0.45, 0.3, 0.2, 0.1)):
        """Largest forward speed <= cmd's whose corridor is free of LiDAR returns (0 if none), with
        the data of the last begin(). Used as a speed limiter behind a planner; no hysteresis."""
        _, _, pts, _, _, lat = self._in
        v, delta = cmd
        if not _finite(v, delta) or abs(delta) >= math.pi / 2:
            return 0.0
        for s in steps:
            if lidar_free(pts, (v * s, delta), self.p, lat):
                return v * s
        return 0.0
