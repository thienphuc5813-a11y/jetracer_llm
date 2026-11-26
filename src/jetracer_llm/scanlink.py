"""LaserScan over local UDP: ROS node (Python 2.7) -> Speed Track runner (Python 3.6).

One datagram per scan, loopback only. The packet carries the scan AGE at sending time (both
processes run on the same machine, transit is well below 1 ms), so clocks need not be shared.
"""
from __future__ import division
import socket
import struct
import threading
import time

MAGIC = b'JRS1'
HEAD = struct.Struct('<4sIfffffI')       # magic, seq, age, angle_min, angle_inc, range_min, range_max, n
PORT = 47801
MAX_N = 8000


def pack(seq, age, angle_min, angle_inc, range_min, range_max, ranges):
    n = len(ranges)
    if n > MAX_N:
        raise ValueError('too many beams: %d' % n)
    return HEAD.pack(MAGIC, seq & 0xffffffff, age, angle_min, angle_inc, range_min, range_max, n) + \
        struct.pack('<%df' % n, *ranges)


def unpack(data):
    """dict or None for anything that is not a well-formed packet."""
    if len(data) < HEAD.size:
        return None
    magic, seq, age, amin, ainc, rmin, rmax, n = HEAD.unpack_from(data)
    if magic != MAGIC or n > MAX_N or len(data) != HEAD.size + 4 * n:
        return None
    return dict(seq=seq, age=age, angle_min=amin, angle_inc=ainc, range_min=rmin, range_max=rmax,
                ranges=struct.unpack_from('<%df' % n, data, HEAD.size))


class Receiver(object):
    """Background reader; latest() -> (scan dict, age now in seconds) or None. Python 3 only."""

    def __init__(self, port=PORT, clock=None):
        self.clock = clock or time.monotonic
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.settimeout(0.2)
        self.lock, self.scan, self.t, self.n, self.on = threading.Lock(), None, 0.0, 0, True
        self.th = threading.Thread(target=self._run)
        self.th.daemon = True
        self.th.start()

    def _run(self):
        while self.on:
            try:
                data = self.sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            s = unpack(data)
            if s is not None:
                with self.lock:
                    self.scan, self.t, self.n = s, self.clock(), self.n + 1

    def latest(self):
        with self.lock:
            if self.scan is None:
                return None
            return self.scan, max(0.0, self.scan['age']) + self.clock() - self.t

    def close(self):
        self.on = False
        self.sock.close()
        self.th.join(1.0)
