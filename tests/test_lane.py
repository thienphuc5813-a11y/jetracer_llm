import os, sys, unittest
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from jetracer_llm import lane as L
import sim_track as S


def road(dx=0, road_c=(30, 30, 30), floor=(230, 230, 230), line=(20, 110, 240)):
    """Straight road in perspective, vanishing point shifted by dx px (+ = bends right)."""
    img = np.zeros((224, 224, 3), np.uint8)
    img[:] = floor
    img[:70] = 150
    pts = np.array([[112 - 8 + dx, 75], [112 + 8 + dx, 75], [210, 223], [14, 223]])
    cv2.fillPoly(img, [pts], road_c)
    cv2.polylines(img, [pts], True, line, 3)
    return img


def mat():
    """The organiser's test mat (btc photo): black road, white border, red field."""
    return road(floor=(95, 80, 220), line=(240, 240, 240))


def settle(img, n=20, **kw):
    f = L.LaneFollower(**kw)
    f.learn_road([img])
    for k in range(n):
        r = f.update(img, k / 15.0)
    return f, r


class Lane(unittest.TestCase):
    def test_straight_steers_little_and_drives(self):
        r = settle(road())[1]
        self.assertFalse(r['lost'])
        self.assertLess(abs(r['steer']), 0.1)
        self.assertGreater(r['throttle'], 0.6)

    def test_sign_right_is_positive(self):
        self.assertGreater(settle(road(60))[1]['steer'], 0.2)
        self.assertLess(settle(road(-60))[1]['steer'], -0.2)

    def test_dark_floor_needs_only_the_line(self):
        r = settle(road(floor=(45, 45, 45)))[1]
        self.assertFalse(r['lost'])
        self.assertLess(abs(r['steer']), 0.1)

    def test_lost_holds_then_stops(self):
        f, r = settle(road(40))
        blank = np.full((224, 224, 3), 230, np.uint8)
        t = 19 / 15.0
        r1 = f.update(blank, t + 0.2)
        self.assertTrue(r1['lost'])
        self.assertGreater(r1['throttle'], 0.0)
        self.assertEqual(r1['steer'], r['steer'])
        self.assertEqual(f.update(blank, t + 1.0)['throttle'], 0.0)

    def test_never_seen_means_no_throttle(self):
        f = L.LaneFollower()
        f.road = np.array([20.0, 128.0, 128.0])
        self.assertEqual(f.update(np.full((224, 224, 3), 230, np.uint8), 0.0)['throttle'], 0.0)

    def test_test_mat_red_field_white_border(self):
        r = settle(mat())[1]
        self.assertFalse(r['lost'])
        self.assertLess(abs(r['steer']), 0.1)

    def test_reflection_inside_the_road_does_not_pull_the_car(self):
        img = mat()
        cv2.ellipse(img, (128, 150), (16, 16), 0, 0, 360, (175, 175, 175), -1)   # inside the road
        self.assertLess(abs(settle(img)[1]['steer']), 0.05)
        self.assertGreater(abs(settle(img, glare_gap=0)[1]['steer']), 0.10)   # without the bridge it does

    def test_white_floor_beside_the_road_is_not_filled(self):
        f, r = settle(road(line=(230, 230, 230)))                   # white line on white floor
        self.assertEqual(r['mask'][:, :5].sum() + r['mask'][:, -5:].sum(), 0)

    def test_start_on_a_reflection_learns_the_dark_road(self):
        img = mat()
        cv2.ellipse(img, (112, 190), (10, 22), 0, 0, 360, (180, 180, 180), -1)
        f = L.LaneFollower()
        self.assertLess(f.learn_road([img])[0], 60)

    def test_unknown_parameter_rejected(self):
        self.assertRaises(ValueError, L.LaneFollower, kpp=1.0)

    def test_soft_start_and_gentle_speed_up(self):
        f = L.LaneFollower(accel=0.25)
        f.reset_control()
        out = [f.ramp(1.0, k * 0.1) for k in range(50)]
        self.assertEqual(out[0], 0.0)                          # from standstill
        self.assertAlmostEqual(out[20], 0.5, 6)                # +0.25 per second
        self.assertEqual(out[-1], 1.0)
        self.assertEqual(f.ramp(0.3, 5.1), 0.3)                # slowing down is immediate
        f.applied(0.0)                                         # verifier stopped the car ...
        self.assertAlmostEqual(f.ramp(1.0, 5.2), 0.025, 6)     # ... so it starts gently again
        g = L.LaneFollower(accel=0)
        self.assertEqual(g.ramp(0.9, 0.0), 0.9)

    def test_slows_for_a_bend_ahead_before_steering(self):
        # far part of the road bends, near part straight: steering still small, speed already down
        img = mat()
        cv2.fillPoly(img, [np.array([[60, 75], [200, 75], [210, 120], [150, 120]])], (30, 30, 30))
        cv2.fillPoly(img, [np.array([[0, 75], [100, 75], [100, 125], [0, 125]])], (95, 80, 220))
        r1 = settle(img, n=3)[1]
        r0 = settle(img, n=3, v_bend=0.0)[1]
        self.assertGreater(abs(r1['bend']), 0.1)
        self.assertLess(r1['throttle'], r0['throttle'])

    def test_outputs_bounded(self):
        rng = np.random.RandomState(0)
        f = L.LaneFollower()
        for k in range(40):
            r = f.update(rng.randint(0, 255, (224, 224, 3)).astype(np.uint8), k * 0.05)
            self.assertTrue(-1 <= r['steer'] <= 1 and 0 <= r['throttle'] <= 1)


class ClosedLoop(unittest.TestCase):
    def test_bend_of_the_sample_track(self):
        for rev in (False, True):
            r = S.run(S.Track(), S.Camera(), laps=0.25, seconds=60, reverse=rev)
            self.assertTrue(r['ok'], r)
            self.assertLess(r['off'], 0.01)


if __name__ == '__main__':
    unittest.main()
