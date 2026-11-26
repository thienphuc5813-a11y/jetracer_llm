import os, sys, tempfile, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import measure_braking as M


def synth(v0=0.8, dead=0.15, decel=1.2, t_brake=2.0, hz=30, wall=False, noise=0.0):
    t, x, pos = [], 0.0, 0.0
    v = v0
    n = int(6 * hz)
    for i in range(n):
        ti = i / float(hz)
        if ti < t_brake + dead:
            v = v0
        else:
            v = max(0.0, v - decel / hz)
        x += v / hz
        t.append(ti)
        pos = (5.0 - x) if wall else x
        yield ti, pos


class Braking(unittest.TestCase):
    def _csv(self, rows):
        f = tempfile.NamedTemporaryFile('w', suffix='.csv', delete=False)
        f.write('t,pos\n')
        for t, p in rows:
            f.write('%.4f,%.5f\n' % (t, p))
        f.close()
        return f.name

    def test_recovers_decel_and_dead_time(self):
        for wall in (False, True):
            path = self._csv(synth(wall=wall))
            t, x = M.load(path, wall)
            r = M.analyse(t, x, 2.0)
            self.assertAlmostEqual(r['v0'], 0.8, delta=0.03)
            self.assertAlmostEqual(r['decel'], 1.2, delta=0.15)
            self.assertAlmostEqual(r['dead'], 0.15, delta=0.08)
            self.assertFalse(r['coasting'])
            os.unlink(path)

    def test_flags_coasting(self):
        path = self._csv(synth(decel=0.1))
        t, x = M.load(path, False)
        r = M.analyse(t, x, 2.0)
        self.assertTrue(r['coasting'])
        os.unlink(path)


if __name__ == '__main__':
    unittest.main()
