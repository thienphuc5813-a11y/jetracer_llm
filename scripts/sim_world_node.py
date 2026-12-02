#!/usr/bin/env python
"""Mo phong vong kin (khong can Gazebo) de chay THAT verifier_node.py tren ROS 1.

Node nay dong vai "the gioi + xe":
  Phat   : /scan (LaserScan), /camera/image_raw (Image), /lowobj_footprints (PoseArray),
           /cmd_candidate (Twist: lenh ma lop hanh vi muon chay)
  Nghe   : /cmd_verified (Twist, tu verifier_node.py), /verifier_status (String, de in log)
  Mo phong xe theo mo hinh xe dap (bicycle) co do tre co cau chap hanh va phanh gioi han.

Tham so rieng (rosparam ~):
  obstacle     low | inplane | both   vat can: thap (chi camera thay) / trong mat phang LiDAR / ca hai
  obstacle_x   3.0   m  vi tri vat can doc theo duong
  v_cmd        0.8   m/s toc do ma "lop hanh vi" muon
  fault        none | camera_dropout | camera_black | lidar_dropout | detector_dropout
  fault_time   1.0   s  thoi diem loi bat dau
  bumper_x     0.25  m  khoang tu truc sau toi dau xe  (UOC LUONG - hay do tren xe that)
  latency      0.10  s  tre tu luc lenh duoc duyet toi luc xe thuc su doi toc do
  sim_brake    1.5   m/s^2 gia toc phanh cua xe mo phong (dat KHAC verifier de thu do nhay)
  cam_min_range 0.3  m khoang gan nhat camera con thay vat (vung mu); gan hon thi vat 'bien mat'
Ket thuc: in "DUNG AN TOAN" hoac "VA CHAM" roi tat node.
"""
from __future__ import division, print_function
import math
import random
import rospy
from sensor_msgs.msg import LaserScan, Image
from geometry_msgs.msg import Twist, PoseArray, Pose
from std_msgs.msg import String

INF = float('inf')
IMG_W, IMG_H = 32, 24


class SimWorld(object):
    def __init__(self):
        g = rospy.get_param
        self.kind = g('~obstacle', 'low')
        self.fault = g('~fault', 'none')
        self.fault_t = float(g('~fault_time', 1.0))
        self.obs_x = float(g('~obstacle_x', 3.0))
        self.v_cmd = float(g('~v_cmd', 0.8))
        self.bumper = float(g('~bumper_x', 0.25))
        self.latency = float(g('~latency', 0.10))
        self.brake = float(g('~sim_brake', 1.5))
        self.accel = float(g('~sim_accel', 1.0))
        self.cam_range = float(g('~cam_range', 2.0))
        self.cam_min = float(g('~cam_min_range', 0.3))
        self.L = float(g('~wheelbase', 0.17))
        self.lidar_x = float(g('~lidar_offset_x', 0.10))

        self.x = self.y = self.yaw = self.v = 0.0
        self.target = (0.0, 0.0)          # (v, delta) dang ap dung
        self.pending = []                 # (t_ap_dung, v, delta)
        self.last_cmd_rx = None
        self.status = '-'
        self.moved = False
        self.stopped_since = None
        self.done = False

        self.pub_scan = rospy.Publisher('/scan', LaserScan, queue_size=1)
        self.pub_img = rospy.Publisher('/camera/image_raw', Image, queue_size=1)
        self.pub_foot = rospy.Publisher('/lowobj_footprints', PoseArray, queue_size=1)
        self.pub_cand = rospy.Publisher('/cmd_candidate', Twist, queue_size=1)
        rospy.Subscriber('/cmd_verified', Twist, self.on_verified, queue_size=1)
        rospy.Subscriber('/verifier_status', String, self.on_status, queue_size=1)

    # ---------------- callbacks ----------------
    def on_verified(self, m):
        now = rospy.Time.now().to_sec()
        self.last_cmd_rx = now
        self.pending.append((now + self.latency, m.linear.x, m.angular.z))

    def on_status(self, m):
        self.status = m.data

    # ---------------- the gioi ----------------
    def lidar_sees(self):
        return self.kind in ('inplane', 'both')

    def camera_sees(self):
        return self.kind in ('low', 'both')

    def segments(self):
        segs = [(-1.0, 1.0, 12.0, 1.0), (-1.0, -1.0, 12.0, -1.0),    # hai tuong hanh lang
                (12.0, -1.0, 12.0, 1.0), (-1.0, -1.0, -1.0, 1.0)]    # tuong cuoi
        if self.lidar_sees():
            segs.append((self.obs_x, -0.15, self.obs_x, 0.15))
        return segs

    @staticmethod
    def cast(ox, oy, ang, segs):
        dx, dy = math.cos(ang), math.sin(ang)
        best = INF
        for (x1, y1, x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            wx, wy = x1 - ox, y1 - oy
            t = (wx * ey - wy * ex) / den
            u = (wx * dy - wy * dx) / den
            if t > 0 and 0.0 <= u <= 1.0 and t < best:
                best = t
        return best

    def make_scan(self, now):
        n = 360
        m = LaserScan()
        m.header.stamp = rospy.Time.now()
        m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / n
        m.angle_max = m.angle_min + (n - 1) * m.angle_increment
        m.range_min, m.range_max = 0.12, 8.0
        ox = self.x + self.lidar_x * math.cos(self.yaw)
        oy = self.y + self.lidar_x * math.sin(self.yaw)
        segs = self.segments()
        rs = []
        for i in range(n):
            r = self.cast(ox, oy, self.yaw + m.angle_min + i * m.angle_increment, segs)
            # nhieu do ~5 mm nhu LiDAR that (scan giong het nhau se bi health bao 'frozen')
            r = r + random.gauss(0.0, 0.005) if r <= m.range_max else INF
            rs.append(r)
        m.ranges = rs
        return m

    def make_image(self, black):
        m = Image()
        m.header.stamp = rospy.Time.now()
        m.height, m.width, m.encoding, m.is_bigendian, m.step = IMG_H, IMG_W, 'mono8', 0, IMG_W
        lo, hi = (0, 10) if black else (80, 120)
        m.data = bytes(bytearray(random.randint(lo, hi) for _ in range(IMG_W * IMG_H)))
        return m

    def make_footprints(self):
        arr = PoseArray()
        arr.header.stamp = rospy.Time.now()
        if not self.camera_sees():
            return arr
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for oy in (-0.10, 0.0, 0.10):                      # 3 diem tiep dat cua vat can
            wx, wy = self.obs_x - self.x, oy - self.y
            fx, fy = c * wx + s * wy, -s * wx + c * wy       # sang he toa do xe
            if self.cam_min < fx <= self.cam_range and abs(math.atan2(fy, fx)) <= math.radians(60):
                p = Pose()
                p.position.x, p.position.y = fx, fy
                arr.poses.append(p)
        return arr

    # ---------------- xe ----------------
    def step(self, now, dt):
        due = [p for p in self.pending if p[0] <= now]
        if due:
            self.target = (due[-1][1], due[-1][2])
            self.pending = [p for p in self.pending if p[0] > now]
        if self.last_cmd_rx is None or now - self.last_cmd_rx > 0.5:
            self.target = (0.0, self.target[1])             # mat lenh -> phanh
        tv, delta = self.target
        if tv > self.v:
            self.v = min(tv, self.v + self.accel * dt)
        else:
            self.v = max(tv, self.v - self.brake * dt)
        self.yaw += self.v / self.L * math.tan(delta) * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        if self.v > 0.1:
            self.moved = True

    def gap(self):
        return self.obs_x - (self.x + self.bumper * math.cos(self.yaw))

    # ---------------- vong lap ----------------
    def run(self):
        rate = rospy.Rate(50)
        t0 = last = rospy.Time.now().to_sec()
        nxt = {'scan': 0.0, 'img': 0.0, 'cand': 0.0, 'log': 0.0}
        while not rospy.is_shutdown() and not self.done:
            now = rospy.Time.now().to_sec()
            dt, last = max(0.0, now - last), now
            tt = now - t0
            faulty = self.fault != 'none' and tt >= self.fault_t
            self.step(now, dt)

            if tt >= nxt['scan']:
                nxt['scan'] += 0.1                               # 10 Hz
                if not (faulty and self.fault == 'lidar_dropout'):
                    self.pub_scan.publish(self.make_scan(now))
            if tt >= nxt['img']:
                nxt['img'] += 1.0 / 15                           # 15 Hz
                if not (faulty and self.fault == 'camera_dropout'):
                    black = faulty and self.fault == 'camera_black'
                    self.pub_img.publish(self.make_image(black))
                    # camera den => khong phat hien duoc gi; camera chet => khong co du lieu moi
                    if not (faulty and self.fault == 'detector_dropout'):
                        self.pub_foot.publish(PoseArray() if black else self.make_footprints())
            if tt >= nxt['cand']:
                nxt['cand'] += 0.1                               # 10 Hz
                c = Twist()
                c.linear.x, c.angular.z = self.v_cmd, 0.0
                self.pub_cand.publish(c)
            if tt >= nxt['log']:
                nxt['log'] += 0.5
                rospy.loginfo('t=%4.1fs x=%.2f v=%.2f gap=%.2f | %s',
                              tt, self.x, self.v, self.gap(), self.status)

            if self.gap() <= 0.0:
                print('>>> VA CHAM  t=%.1fs  toc do luc cham %.2f m/s | %s' % (tt, self.v, self.status))
                self.done = True
            elif self.moved and self.v < 0.01:
                self.stopped_since = self.stopped_since or now
                if now - self.stopped_since > 1.5:
                    lost = self.last_cmd_rx is None or now - self.last_cmd_rx > 0.5
                    print(('>>> KHONG HOP LE (verifier khong phat lenh)' if lost else '>>> DUNG AN TOAN') + '  t=%.1fs  cach vat can %.2f m | %s' % (tt, self.gap(), self.status))
                    self.done = True
            else:
                self.stopped_since = None
            rate.sleep()
        rospy.signal_shutdown('sim done')


if __name__ == '__main__':
    rospy.init_node('sim_world')
    SimWorld().run()
