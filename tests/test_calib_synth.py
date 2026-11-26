"""Synthetic check: project a board through a known fisheye model, recalibrate."""
import os, sys, unittest
import numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
import calib_fisheye as C


class Synth(unittest.TestCase):
    def test_recovers_intrinsics(self):
        rng = np.random.RandomState(0)
        size = (640, 480)
        K = np.array([[300., 0, 320.], [0, 300., 240.], [0, 0, 1]])
        D = np.array([[0.05], [-0.02], [0.01], [-0.003]])
        objp = C.board_points(9, 6, 0.04)
        views = []
        while len(views) < 30:
            rvec = rng.uniform(-0.6, 0.6, 3)
            tvec = np.array([rng.uniform(-0.25, 0.1), rng.uniform(-0.2, 0.1), rng.uniform(0.35, 0.8)])
            pts, _ = cv2.fisheye.projectPoints(objp, rvec, tvec, K, D)
            p = pts.reshape(-1, 2)
            if (p[:, 0] > 5).all() and (p[:, 0] < 635).all() and (p[:, 1] > 5).all() and (p[:, 1] < 475).all():
                views.append((pts + rng.normal(0, 0.2, pts.shape)).astype(np.float64))
        rms, K2, D2 = C.calibrate(objp, views[:-5], size)
        hold = C.reproj_rms(objp, views[-5:], K2, D2)
        self.assertLess(rms, 0.5)
        self.assertLess(hold, 0.6)
        self.assertLess(abs(K2[0, 0] - 300.0), 5.0)
        m1, m2, nk = C.build_remap(K2, D2, size, 0.5)
        self.assertEqual(m1.shape[:2], (480, 640))


if __name__ == '__main__':
    unittest.main()
