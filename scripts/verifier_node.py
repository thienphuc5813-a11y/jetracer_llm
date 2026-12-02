#!/usr/bin/env python
"""ROS 1 wrapper (Melodic / Noetic, Python 2.7 or 3).

Subscribes : /scan (LaserScan), /camera/image_raw (Image, for health only),
             /cmd_candidate (Twist: linear.x = v [m/s], angular.z = steering angle [rad]),
             /lowobj_footprints (PoseArray: ground-contact points x/y, REAR-AXLE frame),
             /lowobj_area (Float32, optional: anomalous fraction of the road ROI),
             /verifier_reset (Empty: release the blind-zone latch)
Publishes  : /cmd_verified (Twist), /verifier_status (String, with the stamps of the data used)

CONTRACT: the low-obstacle node MUST publish /lowobj_footprints on every processed frame,
even an EMPTY PoseArray. That message is the detector's heartbeat; without it for
health.detector_max_age seconds the camera channel is declared unhealthy.
Health is polled in every control cycle, so a sensor that goes silent is detected.
Without a candidate for cmd_timeout seconds a stop command is published.
Unknown or impossible parameters stop the node at start-up.
"""
from __future__ import division
import math
import threading
import rospy
from sensor_msgs.msg import LaserScan, Image
from geometry_msgs.msg import Twist, PoseArray
from std_msgs.msg import Float32, String, Empty
from jetracer_llm import verifier as V
from jetracer_llm.health import LidarHealth, CameraHealth

HEALTH = dict(max_age=.15, lidar_max_age=.40, detector_max_age=.30, require_detector=True,
              frozen_frames=5, lidar_min_valid_frac=.5, lidar_sector_deg=120, lum_lo=25,
              lum_hi=230, a_max=.35, recover_frames=3)


def _stamp(hdr, now):
    s = hdr.stamp.to_sec()
    return s if s > 0 else now      # some drivers leave the stamp at 0


class Node(object):
    def __init__(self):
        g = rospy.get_param
        vals = dict(g('~vehicle', {}))
        vals.update(g('~verifier', {}))
        self.cmd_timeout = float(vals.pop('cmd_timeout', 0.3))
        if 'lidar_yaw_deg' in vals:
            vals['lidar_yaw'] = math.radians(vals.pop('lidar_yaw_deg'))
        self.p = V.make_params(vals)                    # raises on unknown / impossible values
        h, given = dict(HEALTH), g('~health', {})
        bad = sorted(set(given) - set(h))
        if bad:
            raise ValueError('unknown health parameter(s): ' + ', '.join(bad))
        h.update(given)
        self.lock = threading.RLock()                   # rospy runs every callback in its own thread
        self.ver = V.Verifier(self.p)
        # start NOT ok: a sensor must deliver recover_frames good messages first
        self.lh = LidarHealth(h['lidar_max_age'], h['frozen_frames'], h['lidar_min_valid_frac'],
                              h['lidar_sector_deg'], h['recover_frames'], start_ok=False,
                              yaw=self.p.lidar_yaw, flip=self.p.lidar_flip)
        self.ch = CameraHealth(h['max_age'], h['frozen_frames'], h['lum_lo'], h['lum_hi'], h['a_max'],
                               h['recover_frames'], start_ok=False,
                               detector_max_age=h['detector_max_age'],
                               require_detector=h['require_detector'])
        self.det_max_age = h['detector_max_age']
        self.pts, self.foot, self.area = [], [], 0.0
        self.scan_t = self.foot_t = self.img_t = None   # stamps of the data in use
        self.scan_n = self.foot_n = 0
        self.t_cmd = None
        self.pub = rospy.Publisher('/cmd_verified', Twist, queue_size=1)
        self.pub_s = rospy.Publisher('/verifier_status', String, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)
        # without a large buff_size rospy hands over OLD images although queue_size is 1
        rospy.Subscriber('/camera/image_raw', Image, self.on_img, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber('/lowobj_footprints', PoseArray, self.on_foot, queue_size=1)
        rospy.Subscriber('/lowobj_area', Float32, self.on_area, queue_size=1)
        rospy.Subscriber('/verifier_reset', Empty, self.on_reset, queue_size=1)
        rospy.Subscriber('/cmd_candidate', Twist, self.on_cmd, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.on_timer)

    def on_scan(self, m):
        now = rospy.Time.now().to_sec()
        st = _stamp(m.header, now)
        pts = V.lidar_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, self.p)
        with self.lock:
            self.lh.update(now, st, list(m.ranges), m.angle_min, m.angle_increment, m.range_min, m.range_max)
            self.pts, self.scan_t, self.scan_n = pts, st, self.scan_n + 1

    def on_img(self, m):
        # cheap signature + luminance from a strided sample (no cv_bridge needed)
        now = rospy.Time.now().to_sec()
        st = _stamp(m.header, now)
        step = max(1, len(m.data) // 2000)
        sample = bytearray(m.data[::step])
        lum = sum(sample) / max(1, len(sample))
        with self.lock:
            self.img_t = st
            self.ch.update(now, st, hash(bytes(sample)), lum, self.area)

    def on_foot(self, m):
        now = rospy.Time.now().to_sec()
        st = _stamp(m.header, now)
        with self.lock:
            self.foot = [(q.position.x, q.position.y) for q in m.poses]
            self.foot_t, self.foot_n = st, self.foot_n + 1
            if now - st <= self.det_max_age:            # a late result is no heartbeat
                self.ch.note_detector(now)

    def on_area(self, m):
        with self.lock:
            self.area = m.data

    def on_reset(self, _):
        with self.lock:
            self.ver.release_latch()

    def on_cmd(self, m):
        with self.lock:
            now = rospy.Time.now().to_sec()
            dt = 0.0 if self.t_cmd is None else min(0.5, max(0.0, now - self.t_cmd))
            self.t_cmd = now
            lid_ok, cam_ok = self.lh.usable(now), self.ch.usable(now)
            ages = [now - t for t, ok in ((self.scan_t, lid_ok), (self.foot_t, cam_ok)) if ok and t is not None]
            r = self.ver.verify((m.linear.x, m.angular.z), lid_ok, cam_ok, self.pts, self.foot,
                                frame_id=(self.scan_n, self.foot_n), data_age=max(ages + [0.0]), dt=dt)
            self._publish(r.cmd if r.accept else (0.0, r.cmd[1]), r.mode, r.accept, r.reason, now)

    def on_timer(self, _=None):
        with self.lock:
            now = rospy.Time.now().to_sec()
            if self.t_cmd is None or now - self.t_cmd > self.cmd_timeout:
                self._publish((0.0, 0.0), V.NONE, False, 'no candidate command', now)

    def _publish(self, cmd, mode, accept, reason, now):
        out = Twist()
        out.linear.x, out.angular.z = cmd
        self.pub.publish(out)
        f = lambda t: '-' if t is None else '%.3f' % t
        self.pub_s.publish(String('%s accept=%s %s | lidar:%s camera:%s | t=%.3f scan_t=%s img_t=%s det_t=%s n_lidar=%d n_cam=%d' % (
            mode, accept, reason, self.lh.reason, self.ch.last_reason, now, f(self.scan_t), f(self.img_t),
            f(self.foot_t), len(self.pts), len(self.foot))))


if __name__ == '__main__':
    rospy.init_node('verifier')
    Node()
    rospy.spin()
