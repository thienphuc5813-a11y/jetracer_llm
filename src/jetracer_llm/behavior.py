"""Behaviour layer for the Smart City round: junction manoeuvres now, signs / lights on top (see Behavior).

numpy-free, Python 2.7 / 3. Junctions follow each other every ~1 m on the grid while the camera
sees ~0.6 m ahead, so 'the junction is gone' never happens. A manoeuvre therefore:
  starts, for a turn, as soon as the junction is seen (lane result 'junction': the car needs room),
  for straight on, when it reaches the NEAR half of the image ('junction_near'),
  ends by dead reckoning from the commanded speed and steering: 'straight' after cross_d metres,
  'left'/'right' after turn_deg of heading change (or timeout),
  then a cool-down distance during which the same junction cannot trigger again.
"""
from __future__ import division
import math

JDEFAULTS = dict(
    enter_turn=0.25,     # 'junction' share (whole traced road) that starts a TURN: early, the car needs room
    enter=0.30,          # 'junction_near' share that starts going STRAIGHT across: the junction reached the car
    cross_d=0.80,        # m driven in 'straight' mode before the junction counts as passed
    turn_deg=70.0,       # estimated heading change that ends a turn (the lane follower finishes it) ...
    leave=0.10,          # ... once the junction has also left the near half of the image
    max_time=5.0,        # s, a manoeuvre never lasts longer
    cool_d=0.35,         # m after a manoeuvre before the next junction may trigger
    wheelbase=0.17, steer_max_deg=30.0,
    v_full=0.8)          # m/s at throttle fraction 1 (same meaning as in avoid.py; MEASURE)


def jparams(**kw):
    bad = set(kw) - set(JDEFAULTS)
    if bad:
        raise ValueError('unknown junction parameter(s): %s' % ', '.join(sorted(bad)))
    p = dict(JDEFAULTS)
    p.update(kw)
    return p


class Junctions(object):
    """update(t, lane, frac, steer) -> lane mode for the NEXT frame ('centre' / 'straight' / 'left' / 'right').
    plan(cmd): what to do at the next junction; without a plan default ('straight') is used.
    frac / steer: what was really sent to the car in the previous frame (for dead reckoning)."""

    def __init__(self, default='straight', **kw):
        self.p = jparams(**kw)
        self.default = default
        self.queue = []
        self.state, self.cmd, self.t, self.d, self.yaw, self.t0 = 'follow', None, None, 0.0, 0.0, None
        self.done = []                          # (t, cmd) of finished manoeuvres, for the log

    def plan(self, cmd):
        if cmd not in ('straight', 'left', 'right'):
            raise ValueError(cmd)
        self.queue = [cmd]                      # the newest instruction wins

    @property
    def mode(self):
        # outside a turn the follower IGNORES junction rows ('straight'): a side road opening ahead
        # must not pull the car before the manoeuvre even starts
        return self.cmd if self.state == 'in' else 'straight'

    def update(self, t, lane, frac, steer):
        p = self.p
        dt = 0.0 if self.t is None else max(0.0, min(0.5, t - self.t))
        self.t = t
        v = p['v_full'] * max(0.0, frac)
        self.d += v * dt
        self.yaw += v * math.tan(steer * math.radians(p['steer_max_deg'])) / p['wheelbase'] * dt
        if self.state == 'follow':
            nxt = self.queue[0] if self.queue else self.default
            go = (lane.get('junction', 0.0) >= p['enter_turn'] if nxt in ('left', 'right')
                  else lane.get('junction_near', 0.0) >= p['enter'])
            if go and not lane.get('lost'):
                self.cmd = self.queue.pop(0) if self.queue else self.default
                self.state, self.d, self.yaw, self.t0 = 'in', 0.0, 0.0, t
        elif self.state == 'in':
            finished = (self.d >= p['cross_d'] if self.cmd == 'straight' else
                        abs(math.degrees(self.yaw)) >= p['turn_deg'] and lane.get('junction_near', 1.0) <= p['leave'])
            if finished or t - self.t0 > p['max_time']:
                self.done.append((t, self.cmd if finished else self.cmd + ' (timeout)'))
                self.state, self.d = 'cool', 0.0
        elif self.state == 'cool' and self.d >= p['cool_d']:
            self.state = 'follow'
        return self.mode


# ---------------------------------------------------------------- signs, lights, stop line
BDEFAULTS = dict(
    window=5, confirm=3,   # a class counts when seen in >= confirm of the last `window` detector results
    max_age=0.6,           # s, older detector results are ignored (detector stalled)
    min_h=0.06,            # box height / picture height: smaller = too far away to act on yet
    stop_row=0.80,         # stop line at this image row (fraction of height) = the bumper is at the line. MEASURE
    slow_row=0.55,         # stop line below this row while a stop is pending -> approach slowly
    approach=0.45,         # throttle scale while approaching a pending stop
    stop_h=0.22,           # no stop line found: stop when the STOP sign / light box is this tall. MEASURE
    stop_hold=3.0,         # s standing still at a STOP sign
    green_confirm=3,       # green seen in this many consecutive results (and no red) releases a red stop
    ignore_after=4.0,      # s after leaving a stop during which the same kind of stop cannot trigger again
    limit_scale=0.5, limit_time=6.0,    # speed_limit sign: throttle scale and duration
    ped_scale=0.5, ped_time=4.0,        # pedestrian sign
    no_entry='log')        # what a no_entry sign does: 'log' only (meaning is set by the final-round guideline)

STOP_CLASSES = ('light_red', 'light_yellow')


def bparams(**kw):
    bad = set(kw) - set(BDEFAULTS)
    if bad:
        raise ValueError('unknown behaviour parameter(s): %s' % ', '.join(sorted(bad)))
    p = dict(BDEFAULTS)
    p.update(kw)
    return p


class Behavior(object):
    """update(t, lane, det) -> dict(scale, stop, state, why).
    lane: LaneFollower result (uses 'stop_line'); det: AsyncDetector.latest() or None, i.e.
    (detections, frame time, inference s); detections are dicts with name / score / box (pixels)
    and the picture height must be given as img_h. A Junctions object receives the turn signs.

    Safety rule: a red (or yellow) light is NEVER released by a timeout, only by a confirmed green.
    Standing too long loses time; passing a red light voids the whole run."""

    def __init__(self, junctions=None, img_h=360, **kw):
        self.p = bparams(**kw)
        self.nav, self.img_h = junctions, float(img_h)
        self.hist = []                      # last `window` lists of class names (close enough)
        self.last_det_t = None
        self.state = 'drive'                # drive | approach | stopped
        self.reason = None                  # 'light' | 'sign' while a stop is pending / active
        self.t_stop = None
        self.greens = 0
        self._tall = 0.0                    # tallest STOP sign / red-yellow light box, share of picture height
        self.until = {}                     # kind -> time until which it is ignored / active
        self.events = []                    # (t, text) for the log

    def _note(self, t, text):
        self.events.append((t, text))

    def _feed(self, t, det):
        """add a fresh detector result to the history; returns the names in it"""
        if det is None:
            return None
        dets, t_frame, _ = det
        if self.last_det_t is not None and t_frame <= self.last_det_t:
            return None                     # same result as last frame
        if t - t_frame > self.p['max_age']:
            return None
        self.last_det_t = t_frame
        names = [d['name'] for d in dets
                 if d.get('name') != 'ERROR' and (d['box'][3] - d['box'][1]) / self.img_h >= self.p['min_h']]
        self.hist = (self.hist + [names])[-self.p['window']:]
        self._tall = max([(d['box'][3] - d['box'][1]) / self.img_h for d in dets
                          if d.get('name') in STOP_CLASSES + ('stop',)] + [0.0])
        return names

    def seen(self, name):
        return sum(name in h for h in self.hist) >= self.p['confirm']

    def update(self, t, lane, det):
        p = self.p
        fresh = self._feed(t, det)
        if fresh is not None:
            self.greens = self.greens + 1 if ('light_green' in fresh and not any(c in fresh for c in STOP_CLASSES)) else 0
        # ---- signs that only change the plan or the speed
        for name, cmd in (('turn_left', 'left'), ('turn_right', 'right'), ('go_straight', 'straight')):
            if self.seen(name) and self.until.get(name, -1) < t:
                if self.nav is not None:
                    self.nav.plan(cmd)
                self.until[name] = t + 3.0      # one plan per sign passage
                self._note(t, 'plan %s (sign)' % cmd)
        if self.seen('speed_limit') and self.until.get('limit', -1) < t:
            self.until['limit'] = t + p['limit_time']
            self._note(t, 'speed limit')
        if self.seen('pedestrian') and self.until.get('ped', -1) < t:
            self.until['ped'] = t + p['ped_time']
            self._note(t, 'pedestrian sign')
        if self.seen('no_entry') and self.until.get('no_entry', -1) < t:
            self.until['no_entry'] = t + 3.0
            self._note(t, 'no entry sign (%s)' % p['no_entry'])
        scale = 1.0
        if self.until.get('limit', -1) >= t:
            scale = min(scale, p['limit_scale'])
        if self.until.get('ped', -1) >= t:
            scale = min(scale, p['ped_scale'])
        # ---- stops
        red = any(self.seen(c) for c in STOP_CLASSES)
        if self.state == 'drive':
            if red and self.until.get('light_ignore', -1) < t:
                self.state, self.reason = 'approach', 'light'
                self._note(t, 'red light: stop at the line')
            elif self.seen('stop') and self.until.get('sign_ignore', -1) < t:
                self.state, self.reason = 'approach', 'sign'
                self._note(t, 'STOP sign: stop at the line')
        if self.state == 'approach':
            if self.reason == 'light' and not red and self.greens >= p['green_confirm']:
                self.state, self.reason = 'drive', None       # turned green before we got there
                self._note(t, 'green before the line: go on')
            else:
                line = lane.get('stop_line')
                at_line = line is not None and line >= p['stop_row']
                close = getattr(self, '_tall', 0.0) >= p['stop_h'] and line is None
                if at_line or close:
                    self.state, self.t_stop, self.greens = 'stopped', t, 0
                    self._note(t, 'stopped (%s)' % ('line' if at_line else 'sign size'))
                elif line is not None and line >= p['slow_row']:
                    scale = min(scale, p['approach'])
                else:
                    scale = min(scale, max(p['approach'], 0.7))
        if self.state == 'stopped':
            if self.reason == 'sign' and t - self.t_stop >= p['stop_hold']:
                self.state, self.reason = 'drive', None
                self.until['sign_ignore'] = t + p['ignore_after']
                self._note(t, 'STOP sign done: go')
            elif self.reason == 'light' and not red and self.greens >= p['green_confirm']:
                self.state, self.reason = 'drive', None
                self.until['light_ignore'] = t + p['ignore_after']
                self._note(t, 'green: go')
        stop = self.state == 'stopped'
        why = self.state if self.reason is None else '%s(%s)' % (self.state, self.reason)
        return dict(scale=0.0 if stop else scale, stop=stop, state=self.state, why=why)
