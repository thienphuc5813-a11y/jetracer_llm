"""city_run.py end to end with a fake camera, a fake car and a fake detector (no hardware)."""
import csv, json, math, os, shutil, sys, tempfile, threading, time, unittest
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import sim_city as C
import sim_track as S
import city_run as R


class Source(object):
    """the same city view at 30 Hz"""

    def __init__(self):
        city, cam = C.City(), S.Camera(out=224)
        x, y, yaw = C.start(city, 'south')
        self.img = cv2_resize(cam.view(city, x, y, yaw, np.random.RandomState(0)))
        self.seq = 0

    def get(self, last, timeout):
        time.sleep(1 / 30.0)
        self.seq += 1
        return self.img, time.monotonic(), self.seq

    def close(self):
        pass


def cv2_resize(img):
    import cv2
    return cv2.resize(img, (640, 360))


class Car(object):
    def __init__(self):
        self.cmds, self.lock = [], threading.Lock()

    def drive(self, steer, throttle):
        with self.lock:
            self.cmds.append((time.monotonic(), steer, throttle))

    def stop(self, for_good=False):
        with self.lock:
            self.cmds.append((time.monotonic(), 0.0, 0.0))


class Lights(object):
    """red (close) for the first `red_s` seconds after start, then green"""
    kind = 'fake'

    def __init__(self, red_s):
        self.t0, self.red_s = None, red_s

    def detect(self, bgr):
        if self.t0 is None:
            self.t0 = time.monotonic()
        time.sleep(0.03)
        name = 'light_red' if time.monotonic() - self.t0 < self.red_s else 'light_green'
        return [dict(name=name, cls=0, score=0.9, box=(300.0, 50.0, 330.0, 150.0))]   # 100 px of 360 = close


class EndToEnd(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_red_light_holds_the_car_then_green_releases_it(self):
        car = Car()
        rec = os.path.join(self.dir, 'run')
        s = R.main(['--yes', '--seconds', '4', '--record', rec, '--max-throttle', '0.2'],
                   source=Source(), car=car, detector=Lights(red_s=2.0))
        self.assertGreater(s['frames'], 50)
        t0 = car.cmds[0][0]
        early = [thr for t, _, thr in car.cmds if 0.6 < t - t0 < 1.8]
        late = [thr for t, _, thr in car.cmds if t - t0 > 3.2]
        self.assertEqual(max(early), 0.0)                      # standing at the red light
        self.assertGreater(max(late), 0.0)                     # driving again after green
        for name in ('frames.csv', 'events.csv', 'detections.jsonl', 'summary.json'):
            self.assertTrue(os.path.exists(os.path.join(rec, name)), name)
        with open(os.path.join(rec, 'events.csv')) as f:
            ev = [row[1] for row in csv.reader(f)]
        self.assertTrue(any('red light' in e for e in ev) and any('green' in e for e in ev), ev)
        with open(os.path.join(rec, 'detections.jsonl')) as f:
            dets = [json.loads(l) for l in f]
        self.assertGreater(len(dets), 10)

    def test_unknown_parameter_fails_before_moving(self):
        car = Car()
        self.assertRaises(ValueError, R.main, ['--yes', '--bset', 'stop_hld=3'], source=Source(), car=car)
        self.assertEqual(car.cmds, [])


if __name__ == '__main__':
    unittest.main()
