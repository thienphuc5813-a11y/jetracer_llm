import math, os, socket, sys, time, unittest
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from jetracer_llm import avoid as A
from jetracer_llm import scanlink as K
import sim_track as S

INC = 2 * math.pi / 360


def scan(**at):
    r = [float('inf')] * 360
    for deg, d in at.items():
        r[(int(deg[1:]) * (1 if deg[0] == 'p' else -1) + 180) % 360] = d
    return r


class Scan(unittest.TestCase):
    def pts(self, r, **kw):
        return A.scan_to_points(r, -math.pi, INC, 0.15, 8.0, A.params(**kw))[0][0]

    def test_ros_left_is_negative_y(self):
        x, y = self.pts(scan(p90=1.0))
        self.assertAlmostEqual(x, 0.10, 6)
        self.assertAlmostEqual(y, -1.0, 6)

    def test_mount_yaw_and_flip(self):
        self.assertAlmostEqual(self.pts(scan(p0=1.0))[0], 1.10, 6)
        self.assertAlmostEqual(self.pts(scan(p0=1.0), lidar_yaw_deg=180.0)[0], -0.90, 6)
        self.assertAlmostEqual(self.pts(scan(p90=1.0), lidar_flip=True)[1], 1.0, 6)

    def test_bad_ranges_dropped(self):
        r = scan(p0=1.0)
        r[0], r[1], r[2] = float('nan'), 0.0, 99.0
        pts, share = A.scan_to_points(r, -math.pi, INC, 0.15, 8.0, A.params())
        self.assertEqual(len(pts), 1)
        self.assertAlmostEqual(share, 1 / 360.0)

    def test_unknown_parameter_rejected(self):
        self.assertRaises(ValueError, A.Avoider, road_width=1)


class Link(unittest.TestCase):
    def test_round_trip_and_garbage(self):
        s = K.unpack(K.pack(7, 0.1, -3.0, 0.01, 0.15, 8.0, [1.0, float('inf'), 2.5]))
        self.assertEqual((s['seq'], s['ranges'][0], s['ranges'][2]), (7, 1.0, 2.5))
        self.assertTrue(math.isinf(s['ranges'][1]))
        good = K.pack(1, 0, 0, 1, 0, 1, [1.0] * 10)
        for bad in (b'', b'x' * 50, good[:-1], good + b'0', b'XXXX' + good[4:]):
            self.assertIsNone(K.unpack(bad))

    def test_receiver_age_grows(self):
        clk = [100.0]
        rx = K.Receiver(port=0, clock=lambda: clk[0])
        try:
            self.assertIsNone(rx.latest())
            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            tx.sendto(K.pack(1, 0.12, 0, 1, 0, 1, [1.0]), rx.sock.getsockname())
            for _ in range(100):
                if rx.latest():
                    break
                time.sleep(0.02)
            clk[0] += 0.5
            self.assertAlmostEqual(rx.latest()[1], 0.62, 3)
            tx.close()
        finally:
            rx.close()


class Decide(unittest.TestCase):
    def lane(self):
        m = np.zeros((120, 160), np.uint8)
        m[50:] = 1
        return dict(mask=m, steer=0.0, roi_bottom=0.92)

    def test_no_or_old_or_empty_scan_only_slows(self):
        for s in (None, (np.zeros((0, 2)), 0.9, 1.0), (np.zeros((0, 2)), 0.1, 0.01)):
            o = A.Avoider().update(s, self.lane(), 0.0)
            self.assertIsNone(o['steer'])
            self.assertFalse(o['stop'])
            self.assertLess(o['scale'], 1.0)

    def test_clear_road_leaves_lane_follower_alone(self):
        o = A.Avoider().update((np.array([[3.0, 0.0], [0.0, 2.0]]), 0.1, 1.0), self.lane(), 0.0)
        self.assertEqual((o['steer'], o['scale'], o['why']), (None, 1.0, 'clear'))

    def test_wall_right_in_front_stops(self):
        wall = np.stack([np.full(61, 0.34), np.linspace(-0.8, 0.8, 61)], 1)
        o = A.Avoider().update((wall, 0.0, 1.0), self.lane(), 0.0)
        self.assertTrue(o['stop'])
        self.assertEqual(o['scale'], 0.0)

    def test_obstacle_just_ahead_is_not_taken_for_the_car(self):
        box = np.array([[0.30, y] for y in np.linspace(-0.07, 0.07, 15)])
        self.assertTrue(A.Avoider().update((box, 0.2, 1.0), self.lane(), 0.0, 1.0)['stop'])

    def test_own_body_returns_ignored(self):
        own = np.array([[0.05, 0.09], [0.05, 0.091], [0.15, 0.09], [0.16, -0.09]])
        self.assertEqual(A.Avoider().update((own, 0.0, 1.0), self.lane(), 0.0, 1.0)['why'], 'clear')

    def two_scans(self, a, pts):
        """the same obstacle in two consecutive scans (0.2 s apart, car standing)"""
        a.update((pts, 0.0, 1.0), self.lane(), 0.0)
        return a.update((pts, 0.0, 1.0), self.lane(), 0.2)

    def test_lidar_lost_while_avoiding_stops_until_back(self):
        a, box = A.Avoider(), np.array([[0.6, y] for y in np.linspace(-0.07, 0.07, 15)])
        self.assertFalse(self.two_scans(a, box)['stop'])
        for t in (0.1, 5.0):
            self.assertTrue(a.update(None, self.lane(), t)['stop'])
        self.assertEqual(a.update((np.zeros((0, 2)), 0.1, 1.0), self.lane(), 6.0)['why'], 'clear')

    def test_body_covers_the_bumper(self):
        for front in (0.20, 0.25, 0.35):
            a = A.Avoider(front=front)
            self.assertGreater(a.body[-1] + a.radius, front)

    def test_gate_is_independent_of_camera_and_planner(self):
        # camera sees no road at all, so the planner cannot place the box on it ...
        blind = dict(mask=np.zeros((120, 160), np.uint8), steer=0.0, roi_bottom=0.92)
        box = np.array([[0.60, y] for y in np.linspace(-0.08, 0.08, 17)])
        a = A.Avoider()
        self.assertEqual(a.update((box, 0.0, 1.0), blind, 0.0)['why'], 'clear')
        # ... the verifier still slows the car, and stops it when the box is at the bumper
        self.assertLess(a.gate((box, 0.0, 1.0), 0.0, 1.0), 0.7)
        self.assertEqual(a.gate((box - [0.32, 0], 0.0, 1.0), 0.0, 1.0), 0.0)
        self.assertEqual(a.gate((box + [1.5, 0], 0.0, 1.0), 0.0, 1.0), 1.0)
        self.assertEqual(A.Avoider(gate=False).gate((box, 0.0, 1.0), 0.0, 1.0), 1.0)

    def test_turns_away_from_obstacle(self):
        for sign in (-1, 1):
            box = np.array([[0.55, sign * (0.05 + 0.02 * k)] for k in range(-4, 6)])
            o = self.two_scans(A.Avoider(), box)
            self.assertLess(o['steer'] * sign, 0.0)

    def test_one_scan_floor_hit_does_not_swerve(self):
        # bumpy mat: the car pitches, the LiDAR sees the floor ahead in ONE scan only
        a, hit = A.Avoider(), np.array([[0.65, y] for y in np.linspace(-0.04, 0.04, 5)])
        self.assertEqual(a.update((hit, 0.0, 1.0), self.lane(), 0.0)['why'], 'clear')
        self.assertEqual(a.update((np.zeros((0, 2)), 0.0, 1.0), self.lane(), 0.2)['why'], 'clear')

    def test_floor_hits_at_different_places_are_not_confirmed(self):
        a = A.Avoider()
        for k, y in enumerate((-0.15, 0.15, -0.15, 0.15)):
            hit = np.array([[0.65, y + d] for d in (-0.02, 0.0, 0.02)])
            self.assertEqual(a.update((hit, 0.0, 1.0), self.lane(), 0.2 * k)['why'], 'clear')

    def test_same_scan_twice_is_not_a_confirmation(self):
        a, box = A.Avoider(), np.array([[0.65, y] for y in np.linspace(-0.05, 0.05, 11)])
        for t in (0.0, 0.05, 0.10):                       # camera frames faster than scans: same scan, older
            self.assertEqual(a.update((box, t, 1.0), self.lane(), t)['why'], 'clear')
        self.assertEqual(a.update((box, 0.0, 1.0), self.lane(), 0.2)['why'], 'avoiding')

    def test_confirmation_can_be_switched_off(self):
        box = np.array([[0.65, y] for y in np.linspace(-0.05, 0.05, 11)])
        self.assertEqual(A.Avoider(confirm=1).update((box, 0.0, 1.0), self.lane(), 0.0)['why'], 'avoiding')


class ClosedLoop(unittest.TestCase):
    def drive(self, W, frac, lateral, size, **kw):
        t = S.Track(road_w=W)
        x, y, _ = t.at(frac, lateral)
        t.add_box(x, y, size, size, 0.25, (40, 40, 200))
        return S.run(t, S.Camera(), vmax=0.8, laps=0.16, seconds=40, start=((frac - 0.10) % 1.0, 0),
                     stuck=3.0, **kw)

    def test_passes_beside_box(self):
        for lat in (-0.24, 0.24):
            r = self.drive(0.60, 0.04, lat, 0.12, avoid_kw={})
            self.assertTrue(r['ok'], r['why'])

    def test_middle_of_wide_road(self):
        r = self.drive(0.80, 0.04, 0.0, 0.12, avoid_kw={})
        self.assertTrue(r['ok'], r['why'])

    def test_too_narrow_stops_without_touching(self):
        r = self.drive(0.45, 0.04, 0.0, 0.20, avoid_kw={})
        self.assertTrue(r['why'].startswith('STOPPED'), r['why'])

    def test_same_box_is_hit_without_lidar(self):
        r = self.drive(0.45, 0.04, 0.0, 0.20)                  # guards against a vacuous simulator
        self.assertTrue(r['why'].startswith('HIT'), r['why'])

    def test_camera_fit(self):
        from jetracer_llm import lane as L
        t, c = S.Track(road_w=0.60), S.Camera(pitch_deg=25, hfov=150)
        img = c.view(t, 340 * S.UP * t.mpp, 295 * S.UP * t.mpp, 0.0, np.random.RandomState(0))
        f = L.LaneFollower()
        f.learn_road([img])
        pitch, hfov, rms = A.fit_camera(f.update(img, 0.0)['trace'], f.p['size'], A.params(road_w=0.60))
        self.assertLess(abs(pitch - 25), 1.5)
        self.assertLess(abs(hfov - 150), 8)


if __name__ == '__main__':
    unittest.main()
