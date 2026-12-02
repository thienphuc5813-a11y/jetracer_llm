import os, sys, unittest
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from jetracer_llm import behavior as B
from jetracer_llm import lane as L

H = 360


def box(name, h=0.1, score=0.9):
    return dict(name=name, score=score, box=(100.0, 100.0, 140.0, 100.0 + h * H))


class Run(object):
    """drive a Behavior with one detector result per frame (10 Hz)"""

    def __init__(self, **kw):
        self.nav = B.Junctions()
        self.b = B.Behavior(self.nav, img_h=H, **kw)
        self.t = 0.0

    def step(self, dets=(), stop_line=None, n=1):
        for _ in range(n):
            self.t += 0.1
            o = self.b.update(self.t, dict(stop_line=stop_line), (list(dets), self.t, 0.03))
        return o


class Lights(unittest.TestCase):
    def test_red_stops_at_the_line_and_waits_for_green(self):
        r = Run()
        o = r.step([box('light_red')], n=3)
        self.assertEqual(o['state'], 'approach')
        self.assertGreater(o['scale'], 0.0)
        o = r.step([box('light_red')], stop_line=0.6)
        self.assertLess(o['scale'], 0.5)                       # slow near the line
        o = r.step([box('light_red')], stop_line=0.85)
        self.assertTrue(o['stop'])
        o = r.step([box('light_red')], stop_line=0.85, n=600)  # one minute of red: still standing
        self.assertTrue(o['stop'])
        o = r.step([], stop_line=0.85, n=50)                   # light not visible: NOT a release
        self.assertTrue(o['stop'])
        o = r.step([box('light_green')], stop_line=0.85, n=2)
        self.assertTrue(o['stop'])                             # not yet confirmed
        o = r.step([box('light_green')], stop_line=0.85, n=3)
        self.assertFalse(o['stop'])
        o = r.step([box('light_green')], stop_line=0.85, n=5)
        self.assertEqual(o['state'], 'drive')

    def test_red_and_green_together_is_not_green(self):
        r = Run()
        r.step([box('light_red')], n=3)
        r.step([box('light_red')], stop_line=0.9)
        o = r.step([box('light_red'), box('light_green')], stop_line=0.9, n=20)
        self.assertTrue(o['stop'])

    def test_without_stop_line_stops_when_light_is_close(self):
        r = Run()
        r.step([box('light_red', 0.1)], n=3)
        self.assertFalse(r.step([box('light_red', 0.1)])['stop'])
        self.assertTrue(r.step([box('light_red', 0.3)])['stop'])

    def test_single_false_red_detection_is_ignored(self):
        r = Run()
        r.step([box('light_red')])
        o = r.step([], n=5)
        self.assertEqual(o['state'], 'drive')

    def test_far_away_light_is_not_acted_on(self):
        r = Run()
        self.assertEqual(r.step([box('light_red', 0.03)], n=5)['state'], 'drive')

    def test_stale_detector_results_are_ignored(self):
        b = B.Behavior(img_h=H)
        for k in range(5):
            o = b.update(10.0 + 0.1 * k, {}, ([box('light_red')], 5.0, 0.03))    # frame from 5 s ago
        self.assertEqual(o['state'], 'drive')


class StopSign(unittest.TestCase):
    def test_stop_hold_then_go_and_not_again_at_once(self):
        r = Run(stop_hold=3.0)
        r.step([box('stop')], n=3)
        o = r.step([box('stop')], stop_line=0.85)
        self.assertTrue(o['stop'])
        o = r.step([box('stop')], stop_line=0.85, n=25)
        self.assertTrue(o['stop'])
        o = r.step([box('stop')], stop_line=0.85, n=10)
        self.assertFalse(o['stop'])
        o = r.step([box('stop')], stop_line=0.85, n=10)        # same sign still in view
        self.assertFalse(o['stop'])


class Plans(unittest.TestCase):
    def test_turn_sign_sets_next_junction(self):
        r = Run()
        r.step([box('turn_left')], n=3)
        self.assertEqual(r.nav.queue, ['left'])

    def test_speed_limit_and_pedestrian_slow_down_for_a_while(self):
        r = Run(limit_scale=0.5, limit_time=2.0)
        o = r.step([box('speed_limit')], n=3)
        self.assertEqual(o['scale'], 0.5)
        o = r.step([], n=25)
        self.assertEqual(o['scale'], 1.0)


class JunctionNav(unittest.TestCase):
    def test_turn_ends_after_heading_change_then_cools_down(self):
        j = B.Junctions(v_full=1.0, wheelbase=0.17, steer_max_deg=30.0)
        j.plan('left')
        self.assertEqual(j.update(0.0, dict(junction=0.3, junction_near=0.0), 0.5, 0.0), 'left')
        t = 0.0
        while j.state == 'in' and t < 5:
            t += 0.05
            j.update(t, dict(junction=0.5, junction_near=0.05), 0.5, -1.0)
        self.assertEqual(j.state, 'cool')
        self.assertEqual(j.update(t + 0.05, dict(junction=0.9, junction_near=0.9), 0.5, 0.0), 'straight')

    def test_straight_by_default_and_counts_distance(self):
        j = B.Junctions(v_full=1.0, cross_d=0.5)
        self.assertEqual(j.update(0.0, dict(junction=0.9, junction_near=0.1), 0.5, 0.0), 'straight')
        self.assertEqual(j.state, 'follow')                    # straight waits for the near half
        j.update(0.1, dict(junction=0.9, junction_near=0.5), 0.5, 0.0)
        self.assertEqual((j.state, j.cmd), ('in', 'straight'))
        for k in range(12):
            j.update(0.2 + 0.1 * k, dict(junction=0.9, junction_near=0.9), 0.5, 0.0)
        self.assertEqual(j.state, 'cool')

    def test_bad_plan_rejected(self):
        self.assertRaises(ValueError, B.Junctions().plan, 'uturn')


class LaneCity(unittest.TestCase):
    def road(self):
        img = np.full((224, 224, 3), (205, 205, 205), np.uint8)
        img[:70] = 150
        pts = np.array([[112 - 30, 75], [112 + 30, 75], [215, 223], [9, 223]])
        cv2.fillPoly(img, [pts], (30, 30, 30))
        cv2.polylines(img, [pts], True, (20, 110, 240), 3)
        return img

    def test_stop_line_is_stepped_over_and_reported(self):
        f = L.LaneFollower()
        f.learn_road([self.road()])
        img = self.road()
        poly = np.array([[112 - 30, 75], [112 + 30, 75], [215, 223], [9, 223]])
        m = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(m, [poly], 1)
        img[(m > 0) & (np.arange(224)[:, None] >= 140) & (np.arange(224)[:, None] < 146)] = (235, 235, 235)
        r = f.update(img, 0.0)
        self.assertFalse(r['lost'])
        self.assertIsNotNone(r['stop_line'])
        self.assertAlmostEqual(r['stop_line'], 145 / 224.0, delta=0.05)
        self.assertGreater(len(r['trace']), 30)               # traced on beyond the line

    def test_modes_follow_one_border(self):
        f = L.LaneFollower()
        img = self.road()
        f.learn_road([img])
        for _ in range(3):
            f.update(img, 0.0)                                 # learn widths
        f.mode = 'left'
        f.reset_control()
        self.assertLess(f.update(img, 0.1)['steer'], -0.1)      # turn_ff pulls left on a plain road
        f.mode = 'right'
        f.reset_control()
        self.assertGreater(f.update(img, 0.1)['steer'], 0.1)


class CitySim(unittest.TestCase):
    def test_junction_cases(self):
        import sim_city as C
        self.assertGreaterEqual(C.suite(vmax=0.8, quiet=True), 5)


if __name__ == '__main__':
    unittest.main()
