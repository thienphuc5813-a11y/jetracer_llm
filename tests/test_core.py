import math, os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from jetracer_llm import verifier as V
from jetracer_llm.health import LidarHealth, CameraHealth
from jetracer_llm.latency import FrameTrace, LatencyStats, percentile

P = V.DEFAULT
P0 = P._replace(front_offset=0.0)


class Geometry(unittest.TestCase):
    def test_stop_distance(self):
        self.assertAlmostEqual(V.stop_distance(1.0, P), 0.3 + 1 / 3.0 + 0.1, places=6)

    def test_max_speed_inverts_stop_distance(self):
        for r in (0.5, 1.0, 2.0):
            v = V.max_speed_for_range(r, P)
            self.assertAlmostEqual(V.stop_distance(v, P), r, places=6)
        self.assertEqual(V.max_speed_for_range(0.05, P), 0.0)

    def test_straight_corridor(self):
        c = (1.0, 0.0)
        self.assertTrue(V.in_corridor(0.5, 0.0, c, P))
        self.assertFalse(V.in_corridor(0.5, 0.3, c, P))
        self.assertFalse(V.in_corridor(3.0, 0.0, c, P))
        self.assertFalse(V.in_corridor(-0.1, 0.0, c, P))

    def test_front_offset_extends_corridor_by_exactly_offset(self):
        c = (0.8, 0.0)
        d = V.stop_distance(0.8, P0)
        self.assertTrue(V.in_corridor(d - 0.01, 0.0, c, P0))
        self.assertFalse(V.in_corridor(d + 0.01, 0.0, c, P0))
        self.assertTrue(V.in_corridor(d + P.front_offset - 0.01, 0.0, c, P))
        self.assertFalse(V.in_corridor(d + P.front_offset + 0.01, 0.0, c, P))

    def test_curved_corridor_left_and_right(self):
        d = 0.35
        R = P.wheelbase / math.tan(d)
        a = 0.5 / R
        x, y = R * math.sin(a), R - R * math.cos(a)
        self.assertTrue(V.in_corridor(x, y, (1.0, d), P))
        self.assertFalse(V.in_corridor(x, -y, (1.0, d), P))
        self.assertTrue(V.in_corridor(x, -y, (1.0, -d), P))


class Verify(unittest.TestCase):
    def setUp(self):
        self.v = V.Verifier(P)
        self.cmd = (1.0, 0.0)

    def test_low_obstacle_only_camera_sees(self):
        self.assertFalse(self.v.verify(self.cmd, True, True, [], [(0.6, 0.0)]).accept)

    def test_lidar_only_obstacle(self):
        self.assertFalse(self.v.verify(self.cmd, True, True, [(0.6, 0.0), (0.62, 0.01)], []).accept)

    def test_single_lidar_return_is_noise(self):
        self.assertTrue(self.v.verify(self.cmd, True, True, [(0.6, 0.0)], []).accept)

    def test_hysteresis_three_clear_frames(self):
        v = V.Verifier(P)
        v.verify(self.cmd, True, True, [], [(0.9, 0.0)])          # far: no latch on vanish
        res = [v.verify(self.cmd, True, True, [], []).accept for _ in range(3)]
        self.assertEqual(res, [False, False, True])

    def test_camera_bad_crawl_policy(self):
        r = self.v.verify(self.cmd, True, False, [], [])
        self.assertEqual(r.mode, V.LIDAR_ONLY)
        self.assertTrue(r.accept)
        self.assertEqual(r.cmd[0], P.crawl_speed)

    def test_camera_bad_stop_policy(self):
        v = V.Verifier(P._replace(cam_bad_policy='stop'))
        r = v.verify(self.cmd, True, False, [], [])
        self.assertFalse(r.accept)
        self.assertEqual(r.cmd[0], 0.0)

    def test_lidar_bad_camera_range_cap(self):
        r = self.v.verify(self.cmd, False, True, [], [(0.9, 0.0)])
        self.assertEqual(r.mode, V.CAMERA_ONLY)
        self.assertLess(r.cmd[0], 1.0)
        # stopping distance from the front bumper fits in the free range ahead of the bumper
        self.assertLessEqual(V.stop_distance(r.cmd[0], P), 0.9 - P.front_offset + 1e-6)

    def test_both_bad_rejects(self):
        r = self.v.verify(self.cmd, False, False, [], [])
        self.assertFalse(r.accept)
        self.assertEqual(r.mode, V.NONE)


class Latch(unittest.TestCase):
    cmd = (0.8, 0.0)

    def test_vanish_inside_blind_zone_latches(self):
        v = V.Verifier(P)
        self.assertFalse(v.verify(self.cmd, True, True, [], [(0.40, 0.0)]).accept)
        for _ in range(10):                                   # obstacle no longer reported
            r = v.verify(self.cmd, True, True, [], [])
        self.assertFalse(r.accept)
        self.assertTrue(v.latched)
        v.release_latch()
        res = [v.verify(self.cmd, True, True, [], []).accept for _ in range(3)]
        self.assertEqual(res, [False, False, True])           # still needs 3 clean cycles

    def test_vanish_far_away_does_not_latch(self):
        v = V.Verifier(P)
        v.verify(self.cmd, True, True, [], [(0.75, 0.0)])
        res = [v.verify(self.cmd, True, True, [], []).accept for _ in range(3)]
        self.assertFalse(v.latched)
        self.assertEqual(res, [False, False, True])

    def test_camera_dies_while_obstacle_close_latches(self):
        v = V.Verifier(P)
        v.verify(self.cmd, True, True, [], [(0.40, 0.0)])
        v.verify(self.cmd, True, False, [], [])
        self.assertTrue(v.latched)

    def test_auto_release(self):
        v = V.Verifier(P._replace(latch_frames=5))
        v.verify(self.cmd, True, True, [], [(0.40, 0.0)])
        out = [v.verify(self.cmd, True, True, [], []).accept for _ in range(12)]
        self.assertFalse(v.latched)
        self.assertTrue(out[-1])


class Reviewed(unittest.TestCase):
    """one test per defect found in the code review"""
    N = float('nan')

    def test_steering_away_is_no_latch(self):
        v, o = V.Verifier(P), (0.43, 0.0)
        self.assertFalse(v.verify((0.3, 0.0), True, True, [], [o]).accept)
        for _ in range(6):
            r = v.verify((0.3, 0.6), True, True, [], [(0.43, -0.16)])
        self.assertFalse(v.latched)
        self.assertTrue(r.accept, r.reason)

    def test_slowing_down_is_no_latch(self):
        v = V.Verifier(P)
        v.verify((0.8, 0.0), True, True, [], [(0.42, 0.0)])
        for _ in range(6):
            v.verify((0.1, 0.0), True, True, [], [(0.42, 0.0)])
        self.assertFalse(v.latched)

    def test_latch_blocks_only_commands_that_reach_it(self):
        v = V.Verifier(P)
        v.verify((0.8, 0.0), True, True, [], [(0.40, 0.0)])
        for k in range(6):
            v.begin(True, True, [], [], frame_id=k)
            fwd, back = v.check((0.5, 0.0), 'fwd'), v.check((-0.2, 0.0), 'back')
        self.assertTrue(v.latched)
        self.assertFalse(fwd.accept)
        self.assertTrue(back.accept, back.reason)

    def test_latch_ends_when_passed(self):
        v = V.Verifier(P)
        v.verify((0.8, 0.0), True, True, [], [(0.40, 0.0)])
        v.verify((0.8, 0.0), True, True, [], [])
        self.assertTrue(v.latched)
        v._last = (0.5, 0.0)
        for _ in range(12):
            v._last = (0.5, 0.0)
            v.begin(True, True, [], [], dt=0.1)
        self.assertFalse(v.latched)

    def test_latch_frames_release_while_camera_is_bad(self):
        v = V.Verifier(P._replace(latch_frames=5))
        v.verify((0.8, 0.0), True, True, [], [(0.4, 0.0)])
        for _ in range(12):
            r = v.verify((0.2, 0.0), True, False, [], [])
        self.assertFalse(v.latched)
        self.assertTrue(r.accept, r.reason)

    def test_rejected_behaviour_does_not_block_the_next(self):
        v, blocked_left = V.Verifier(P), [(0.30, 0.25), (0.31, 0.26), (0.32, 0.27)]
        for k in range(5):
            v.begin(True, True, blocked_left, [], frame_id=k)
            self.assertFalse(v.check((0.5, 0.45), 'ObeySign').accept)
            self.assertTrue(v.check((0.5, 0.0), 'Straight').accept)

    def test_hysteresis_counts_sensor_frames(self):
        v = V.Verifier(P)
        v.verify((0.8, 0.0), True, True, [(0.6, 0.0)] * 3, [], frame_id=0)
        same = [v.verify((0.8, 0.0), True, True, [], [], frame_id=1).accept for _ in range(5)]
        self.assertEqual(same, [False] * 5)
        self.assertEqual([v.verify((0.8, 0.0), True, True, [], [], frame_id=k).accept for k in (2, 3)], [False, True])

    def test_reverse_looks_backwards(self):
        back, front = [(-0.2, 0.0), (-0.2, 0.02)], [(0.4, 0.0), (0.4, 0.02)]
        self.assertFalse(V.Verifier(P).verify((-0.5, 0.0), True, True, back, []).accept)
        self.assertTrue(V.Verifier(P).verify((-0.5, 0.0), True, True, front, []).accept)
        self.assertEqual(V.Verifier(P).verify((-2.0, 0.0), True, False, [], []).cmd[0], -P.crawl_speed)
        self.assertFalse(V.Verifier(P).verify((-0.2, 0.0), False, True, [], []).accept)

    def test_not_a_number_is_rejected(self):
        wall = [(0.4, 0.0)] * 5
        for c in ((self.N, 0.0), (0.8, self.N), (float('inf'), 0.0), (0.5, 1.6)):
            r = V.Verifier(P).verify(c, True, True, wall, [])
            self.assertFalse(r.accept)
            self.assertEqual(r.cmd[0], 0.0)
        r = V.Verifier(P).verify((0.8, 0.0), True, True, [], [(self.N, 0.0)])
        self.assertEqual(r.mode, V.LIDAR_ONLY)

    def test_rejection_never_returns_a_moving_command(self):
        for args in ((True, True, [(0.5, 0.0)] * 3, []), (True, False, [(0.4, 0.0)] * 3, []),
                     (False, True, [], [(0.3, 0.0)]), (False, False, [], [])):
            self.assertEqual(V.Verifier(P).verify((0.8, 0.1), *args).cmd[0], 0.0)

    def test_front_corner_in_tight_turn(self):
        for d in (0.45, 0.6):
            R = P.wheelbase / math.tan(d)
            r = math.hypot(R + P.width / 2, P.front_offset)      # circle of the outer front corner
            a = 0.9
            self.assertTrue(V.in_corridor(r * math.sin(a), R - r * math.cos(a), (0.8, d), P))

    def test_camera_range_does_not_depend_on_brakes(self):
        p = P._replace(brake_decel=4.0)
        self.assertAlmostEqual(V.camera_free_range([(1.95, 0.0)], (0.8, 0.0), p), 1.95)

    def test_old_data_lengthen_the_corridor(self):
        pts = [(1.0, 0.0)] * 3
        self.assertTrue(V.Verifier(P).verify((0.8, 0.0), True, True, pts, [], data_age=0.0).accept)
        self.assertFalse(V.Verifier(P).verify((0.8, 0.0), True, True, pts, [], data_age=0.5).accept)

    def test_lidar_mounting(self):
        r = [float('inf')] * 360
        r[0] = 0.5                                                # angle -pi
        inc = 2 * math.pi / 360
        x, y = V.lidar_points(r, -math.pi, inc, 0.1, 8.0, P._replace(lidar_yaw=math.pi))[0]
        self.assertAlmostEqual(x, 0.6, 6)
        r = [float('inf')] * 360
        r[270] = 0.5                                              # +90 deg
        self.assertAlmostEqual(V.lidar_points(r, -math.pi, inc, 0.1, 8.0, P._replace(lidar_flip=True))[0][1], -0.5, 6)

    def test_parameters_checked(self):
        for bad in ({'brake_decel': 0}, {'cam_bad_policy': 'Stop'}, {'typo': 1}, {'min_returns': 0}, {'width': self.N}):
            self.assertRaises(ValueError, V.make_params, bad)
        self.assertEqual(V.make_params({}), P)

    def test_fastest_free(self):
        v = V.Verifier(P)
        for pts, lo, hi in (([], 0.8, 0.8), ([(0.6, 0.0)] * 3, 0.1, 0.6), ([(0.3, 0.0)] * 3, 0.0, 0.0)):
            v.begin(True, True, pts, [])
            s = v.fastest_free((0.8, 0.0))
            self.assertTrue(lo - 1e-9 <= s <= hi + 1e-9, (s, lo, hi))
        self.assertEqual(v.fastest_free((self.N, 0.0)), 0.0)


class Health(unittest.TestCase):
    ARGS = (-math.pi, 2 * math.pi / 360, 0.05, 10.0)

    def test_lidar_stale_frozen_and_recovery(self):
        h = LidarHealth(recover_frames=3)
        rg = [1.0] * 360
        self.assertTrue(h.update(1.0, 0.95, rg, *self.ARGS))
        self.assertFalse(h.update(1.0, 0.5, rg, *self.ARGS))
        for i in range(2):
            self.assertFalse(h.update(2.0 + i, 2.0 + i, [1.0 + i] * 360, *self.ARGS))
        self.assertTrue(h.update(4.0, 4.0, [2.5] * 360, *self.ARGS))
        h2 = LidarHealth(frozen_frames=3)
        out = [h2.update(t, t, rg, *self.ARGS) for t in range(6)]
        self.assertFalse(out[-1])
        self.assertEqual(h2.reason, 'lidar frozen')

    def test_dropout_is_detected_by_polling(self):
        h = LidarHealth(max_age=0.4, recover_frames=2)
        for i in range(3):
            h.update(i * 0.1, i * 0.1, [1.0 + i * 0.01] * 360, *self.ARGS)
        self.assertTrue(h.usable(0.25))
        self.assertFalse(h.usable(0.9))                       # nothing arrived since 0.2
        self.assertEqual(h.reason, 'lidar no data')

    def test_never_received_becomes_bad_and_start_not_ok(self):
        h = LidarHealth(max_age=0.4, start_ok=False)
        self.assertFalse(h.usable(0.0))
        self.assertFalse(h.usable(1.0))

    def test_start_not_ok_needs_recover_frames(self):
        h = CameraHealth(recover_frames=3, start_ok=False, require_detector=False)
        res = [h.update(i * 0.1, i * 0.1, i, 100) for i in range(3)]
        self.assertEqual(res, [False, False, True])

    def test_lidar_few_valid(self):
        h = LidarHealth()
        self.assertFalse(h.update(1.0, 1.0, [float('nan')] * 360, *self.ARGS))

    def test_frozen_scan_with_nan(self):
        h = LidarHealth()
        for i in range(8):
            ok = h.update(i * 0.1, i * 0.1, [1.0] * 359 + [float('nan')], *self.ARGS)
        self.assertFalse(ok)

    def test_sector_of_0_to_2pi_scan(self):
        a = (0.0, 2 * math.pi / 360, 0.05, 10.0)
        right_dead = [1.0] * 60 + [float('inf')] * 300
        left_dead = [float('inf')] * 300 + [1.0] * 60
        for r in (right_dead, left_dead):                         # half of the sector valid: just ok
            self.assertTrue(LidarHealth(min_valid_frac=0.45).update(0.0, 0.0, r, *a))
            self.assertFalse(LidarHealth(min_valid_frac=0.60).update(0.0, 0.0, r, *a))

    def test_camera_checks(self):
        h = CameraHealth(frozen_frames=2, require_detector=False)
        self.assertTrue(h.update(1.0, 1.0, 'a', 100))
        self.assertFalse(h.update(1.0, 1.0, 'b', 5))
        h = CameraHealth(require_detector=False)
        self.assertFalse(h.update(1.0, 1.0, 'a', 100, 0.6))

    def test_detector_heartbeat(self):
        h = CameraHealth(detector_max_age=0.3)
        h.update(0.0, 0.0, 'a', 100)
        h.note_detector(0.0)
        self.assertTrue(h.usable(0.1))
        h.update(0.4, 0.4, 'b', 100)                          # images keep coming ...
        self.assertFalse(h.usable(0.5))                       # ... detector silent for 0.5 s
        self.assertEqual(h.last_reason, 'low-obstacle detector no data')
        h.note_detector(0.5)
        h.update(0.5, 0.5, 'c', 100)
        self.assertTrue(h.usable(0.55))

    def test_detector_never_started(self):
        h = CameraHealth(detector_max_age=0.3, start_ok=False)
        h.usable(0.0)
        for i in range(5):
            h.update(i * 0.1, i * 0.1, i, 100)
        self.assertFalse(h.usable(0.5))


class Latency(unittest.TestCase):
    def test_stats(self):
        st = LatencyStats()
        for i in range(20):
            t = FrameTrace(i, 0.0)
            for k, s in enumerate(['acq', 'remap', 'infer', 'post', 'decide', 'cmd']):
                t.mark(s, 0.01 * (k + 1) * (1 + i / 20.0))
            st.add(t)
        s = st.summary()
        self.assertEqual(s['total']['n'], 20)
        self.assertTrue(st.within_budget())
        self.assertAlmostEqual(percentile([1, 2, 3, 4, 5], 50), 3.0)


if __name__ == '__main__':
    unittest.main()
