"""Per-stage latency probe: L = t_acq + t_remap + t_infer + t_post + t_decide + t_cmd.
First timestamp = camera capture stamp, last = command publication (same clock).
"""
from __future__ import division
import csv

STAGES = ['acq', 'remap', 'infer', 'post', 'decide', 'cmd']
BUDGET = {'acq': .060, 'remap': .010, 'infer': .100, 'post': .020,
          'decide': .010, 'cmd': .020}      # planned targets (s), not measurements
LIMIT = 0.300


def percentile(xs, q):
    """Linear-interpolated percentile, q in [0, 100]."""
    s = sorted(xs)
    if not s:
        return float('nan')
    k = (len(s) - 1) * q / 100.0
    lo = int(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


class FrameTrace(object):
    """Collect stage-end timestamps for one frame, in STAGES order.
    t_capture is the driver's capture stamp; mark(stage, t) is the end time of
    that stage."""

    def __init__(self, frame_id, t_capture):
        self.frame_id, self.t0, self.marks = frame_id, t_capture, {}

    def mark(self, stage, t):
        self.marks[stage] = t

    def durations(self):
        out, prev = {}, self.t0
        for s in STAGES:
            if s in self.marks:
                out[s] = self.marks[s] - prev
                prev = self.marks[s]
        return out

    def total(self):
        return (self.marks[STAGES[-1]] - self.t0) if STAGES[-1] in self.marks else None


class LatencyStats(object):
    def __init__(self):
        self.rows = []

    def add(self, trace):
        d, tot = trace.durations(), trace.total()
        if tot is None:
            return          # incomplete frame: dropped, count it separately
        d['total'] = tot
        d['frame_id'] = trace.frame_id
        self.rows.append(d)

    def summary(self):
        res = {}
        for k in STAGES + ['total']:
            xs = [r[k] for r in self.rows if k in r]
            if xs:
                res[k] = {'mean': sum(xs) / len(xs), 'p50': percentile(xs, 50),
                          'p95': percentile(xs, 95), 'max': max(xs), 'n': len(xs)}
        return res

    def within_budget(self):
        t = self.summary().get('total')
        return bool(t) and t['p95'] <= LIMIT

    def write_csv(self, path):
        with open(path, 'w') as f:
            w = csv.writer(f)
            w.writerow(['frame_id'] + STAGES + ['total'])
            for r in self.rows:
                w.writerow([r['frame_id']] + [r.get(s, '') for s in STAGES] + [r['total']])
