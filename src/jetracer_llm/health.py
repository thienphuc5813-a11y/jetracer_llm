"""Sensor health monitors (Table I of the proposal). Pure Python (2.7 / 3).

update(...) is called when a message ARRIVES; usable(now) must be called every control
cycle, because a sensor that stops publishing never triggers update() again.
"""
from __future__ import division
import math


class _Monitor(object):
    name = 'sensor'

    def __init__(self, max_age, recover_frames=3, start_ok=True):
        self.max_age = max_age
        self.recover_frames = recover_frames
        self.ok = start_ok
        self._good = 0
        self.reason = 'ok' if start_ok else 'waiting for data'
        self._rx = None          # time the last message arrived
        self._t0 = None          # first time usable() was called (grace reference)

    def _set(self, healthy, reason):
        if not healthy:
            self.ok, self._good, self.reason = False, 0, reason
        else:
            self._good += 1
            if not self.ok and self._good >= self.recover_frames:
                self.ok, self.reason = True, 'ok'
        return self.ok

    def poll(self, now):
        """Mark unhealthy if no message arrived for max_age (dropout)."""
        if self._t0 is None:
            self._t0 = now
        ref = self._rx if self._rx is not None else self._t0
        if now - ref > self.max_age:
            self._set(False, self.name + ' no data')
        return self.ok

    def usable(self, now):
        return self.poll(now)


class LidarHealth(_Monitor):
    name = 'lidar'

    def __init__(self, max_age=0.40, frozen_frames=5, min_valid_frac=0.5,
                 sector_deg=120.0, recover_frames=3, start_ok=True, yaw=0.0, flip=False):
        _Monitor.__init__(self, max_age, recover_frames, start_ok)
        self.frozen_frames = frozen_frames
        self.min_valid_frac, self.sector = min_valid_frac, math.radians(sector_deg)
        self.yaw, self.flip = yaw, flip              # LiDAR mounting, as in verifier.Params
        self._prev, self._same = None, 0

    def update(self, now, stamp, ranges, angle_min, angle_inc, range_min, range_max):
        self._rx = now
        if now - stamp > self.max_age:
            return self._set(False, 'lidar stale')
        sig = tuple(None if r != r else r for r in ranges)     # NaN != NaN would hide a frozen scan
        self._same = self._same + 1 if sig == self._prev else 0
        self._prev = sig
        if self._same >= self.frozen_frames:
            return self._set(False, 'lidar frozen')
        half, n_all, n_ok = self.sector / 2.0, 0, 0
        for i, r in enumerate(ranges):
            a = angle_min + i * angle_inc
            a = (-a if self.flip else a) + self.yaw
            if abs(math.atan2(math.sin(a), math.cos(a))) <= half:    # also for 0..2pi scans
                n_all += 1
                if r == r and range_min <= r <= range_max:
                    n_ok += 1
        if n_all == 0 or n_ok / n_all < self.min_valid_frac:
            return self._set(False, 'lidar few valid beams')
        return self._set(True, 'ok')


class CameraHealth(_Monitor):
    name = 'camera'

    def __init__(self, max_age=0.15, frozen_frames=5, lum_lo=25.0, lum_hi=230.0,
                 a_max=0.35, recover_frames=3, start_ok=True,
                 detector_max_age=0.30, require_detector=True):
        _Monitor.__init__(self, max_age, recover_frames, start_ok)
        self.frozen_frames = frozen_frames
        self.lum_lo, self.lum_hi, self.a_max = lum_lo, lum_hi, a_max
        self.detector_max_age, self.require_detector = detector_max_age, require_detector
        self._det_rx = None
        self._prev, self._same = None, 0
        self.last_reason = self.reason

    def note_detector(self, now):
        """Heartbeat from the low-obstacle detector (publish even an EMPTY list)."""
        self._det_rx = now

    def update(self, now, stamp, signature, mean_lum, anomalous_frac=0.0):
        self._rx = now
        if now - stamp > self.max_age:
            return self._set(False, 'camera stale')
        self._same = self._same + 1 if signature == self._prev else 0
        self._prev = signature
        if self._same >= self.frozen_frames:
            return self._set(False, 'camera frozen')
        if not (self.lum_lo <= mean_lum <= self.lum_hi):
            return self._set(False, 'camera luminance out of range')
        if anomalous_frac > self.a_max:
            return self._set(False, 'camera anomalous area too large')
        return self._set(True, 'ok')

    def usable(self, now):
        self.poll(now)
        if self.ok and self.require_detector:
            ref = self._det_rx if self._det_rx is not None else self._t0
            if now - ref > self.detector_max_age:
                self.last_reason = 'low-obstacle detector no data'
                return False
        self.last_reason = self.reason
        return self.ok
