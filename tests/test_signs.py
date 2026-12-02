import os, sys, time, unittest
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from jetracer_llm import signs as G

NC = len(G.CLASSES)


def head(rows, n=50, layout='cn'):
    """fake YOLOv8 output: rows = [(cx, cy, w, h, cls, score)] in letterboxed pixels"""
    a = np.zeros((n, 4 + NC), np.float32)
    for i, (cx, cy, w, h, c, s) in enumerate(rows):
        a[i, :4] = (cx, cy, w, h)
        a[i, 4 + c] = s
    return (a.T if layout == 'cn' else a)[None]


class Decode(unittest.TestCase):
    def test_letterbox_maps_back_to_original_pixels(self):
        img = np.zeros((720, 1280, 3), np.uint8)
        lb, s, pad = G.letterbox(img, 320)
        self.assertEqual(lb.shape, (320, 320, 3))
        self.assertEqual(pad, (0, 70))
        # a box at the original centre, 128 px wide
        cx, cy = 640 * s + pad[0], 360 * s + pad[1]
        d = G.decode(head([(cx, cy, 128 * s, 128 * s, 0, 0.9)]), s, pad, (720, 1280))
        self.assertEqual(d[0]['name'], 'stop')
        np.testing.assert_allclose(d[0]['box'], (576, 296, 704, 424), atol=1e-3)

    def test_both_output_layouts(self):
        for lay in ('cn', 'nc'):
            d = G.decode(head([(100, 100, 20, 20, 7, 0.8)], layout=lay), 1.0, (0, 0), (320, 320))
            self.assertEqual(d[0]['name'], 'light_red')

    def test_threshold_and_nms(self):
        rows = [(100, 100, 40, 40, 0, 0.9), (102, 101, 40, 40, 0, 0.7),      # same sign twice
                (100, 100, 40, 40, 7, 0.6),                                   # other class, same place: kept
                (200, 200, 40, 40, 1, 0.2)]                                   # below conf
        d = G.decode(head(rows), 1.0, (0, 0), (320, 320), conf=0.4)
        self.assertEqual(sorted(x['name'] for x in d), ['light_red', 'stop'])

    def test_wrong_class_count_is_reported(self):
        self.assertRaises(ValueError, G.decode, np.zeros((1, 9, 50)), 1.0, (0, 0), (320, 320))

    def test_empty(self):
        self.assertEqual(G.decode(head([]), 1.0, (0, 0), (320, 320)), [])


class Async(unittest.TestCase):
    def test_runs_newest_frame_and_keeps_its_time(self):
        class Slow(object):
            def detect(self, bgr):
                time.sleep(0.05)
                return [dict(name='stop', v=int(bgr[0, 0, 0]))]
        a = G.AsyncDetector(Slow())
        try:
            for k in range(5):
                a.submit(np.full((4, 4, 3), k, np.uint8), 10.0 + k)
            for _ in range(100):
                r = a.latest()
                if r and r[1] == 14.0:
                    break
                time.sleep(0.02)
            self.assertEqual((r[0][0]['v'], r[1]), (4, 14.0))
        finally:
            a.close()

    def test_errors_do_not_kill_the_thread(self):
        class Bad(object):
            def detect(self, bgr):
                raise RuntimeError('boom')
        a = G.AsyncDetector(Bad())
        try:
            a.submit(np.zeros((2, 2, 3), np.uint8), 1.0)
            for _ in range(100):
                if a.latest():
                    break
                time.sleep(0.02)
            self.assertEqual(a.latest()[0][0]['name'], 'ERROR')
            self.assertTrue(a.th.is_alive())
        finally:
            a.close()


if __name__ == '__main__':
    unittest.main()
