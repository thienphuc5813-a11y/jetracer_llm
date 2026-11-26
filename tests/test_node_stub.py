"""Drive scripts/verifier_node.py with a FAKE rospy (no ROS needed) to test the wiring:
health polling, dropout detection, detector heartbeat, latch + /verifier_reset."""
import math, os, sys, types, unittest


def load_source(name, path):
    # works on Python 2.7 and 3.x (imp is gone in 3.12)
    try:
        import importlib.util as u
        spec = u.spec_from_file_location(name, path)
        mod = u.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    except ImportError:
        import imp
        return imp.load_source(name, path)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))


class _Obj(object):
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeRospy(types.ModuleType):
    def __init__(self):
        types.ModuleType.__init__(self, 'rospy')
        self.t = 0.0
        self.params = {}
        self.subs = {}
        self.pubs = {}

    class Time(object):
        pass

    def get_param(self, name, default=None):
        return self.params.get(name, default)

    def Publisher(self, topic, cls, queue_size=1):
        out = []
        self.pubs[topic] = out
        return _Obj(publish=out.append)

    def Subscriber(self, topic, cls, cb, queue_size=1, buff_size=65536):
        self.subs[topic] = cb
        self.buff = getattr(self, 'buff', {})
        self.buff[topic] = buff_size

    def Duration(self, s):
        return s

    def Timer(self, period, cb):
        self.timer = cb


def _msg_modules(rospy):
    class Time(object):
        def __init__(self, s): self.s = s
        def to_sec(self): return self.s
    rospy.Time.now = staticmethod(lambda: Time(rospy.t))
    rospy._Time = Time

    class Twist(object):
        def __init__(self):
            self.linear = _Obj(x=0.0, y=0.0, z=0.0)
            self.angular = _Obj(x=0.0, y=0.0, z=0.0)
    mods = {
        'sensor_msgs': types.ModuleType('sensor_msgs'),
        'sensor_msgs.msg': types.ModuleType('sensor_msgs.msg'),
        'geometry_msgs': types.ModuleType('geometry_msgs'),
        'geometry_msgs.msg': types.ModuleType('geometry_msgs.msg'),
        'std_msgs': types.ModuleType('std_msgs'),
        'std_msgs.msg': types.ModuleType('std_msgs.msg'),
    }
    mods['sensor_msgs.msg'].LaserScan = object
    mods['sensor_msgs.msg'].Image = object
    mods['geometry_msgs.msg'].Twist = Twist
    mods['geometry_msgs.msg'].PoseArray = object
    mods['std_msgs.msg'].Float32 = object
    mods['std_msgs.msg'].Empty = object
    mods['std_msgs.msg'].String = lambda s: s
    return mods


class NodeTest(unittest.TestCase):
    def setUp(self):
        self.rospy = FakeRospy()
        mods = _msg_modules(self.rospy)
        mods['rospy'] = self.rospy
        self._saved = dict((k, sys.modules.get(k)) for k in mods)
        sys.modules.update(mods)
        self.mod = load_source('verifier_node_under_test',
                                   os.path.join(HERE, '..', 'scripts', 'verifier_node.py'))
        self.node = self.mod.Node()
        self.T = sys.modules['rospy']._Time
        self.seq = 0

    def tearDown(self):
        for k, v in self._saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v

    # --- helpers that behave like the real topics
    def scan(self, obstacle_x=None):
        self.seq += 1
        n = 360
        rs = [3.0 + 0.001 * ((i * 7 + self.seq) % 5) for i in range(n)]   # noisy, never identical
        if obstacle_x is not None:
            for i in range(n):
                a = -math.pi + i * 2 * math.pi / n
                if abs(a) < 0.15:
                    rs[i] = obstacle_x
        m = _Obj(header=_Obj(stamp=self.T(self.rospy.t)), ranges=rs, angle_min=-math.pi,
                 angle_increment=2 * math.pi / n, range_min=0.12, range_max=8.0)
        self.rospy.subs['/scan'](m)

    def image(self):
        self.seq += 1
        data = bytes(bytearray(((i * 13 + self.seq * 7) % 40) + 80 for i in range(1200)))
        self.rospy.subs['/camera/image_raw'](_Obj(header=_Obj(stamp=self.T(self.rospy.t)), data=data))

    def foot(self, pts=(), late=0.0):
        poses = [_Obj(position=_Obj(x=x, y=y)) for (x, y) in pts]
        self.rospy.subs['/lowobj_footprints'](_Obj(header=_Obj(stamp=self.T(self.rospy.t - late)), poses=poses))

    def cmd(self, v=0.8):
        c = sys.modules['geometry_msgs.msg'].Twist()
        c.linear.x, c.angular.z = v, 0.0
        self.rospy.subs['/cmd_candidate'](c)
        return self.rospy.pubs['/cmd_verified'][-1].linear.x

    def tick(self, dt=0.1, scan=True, image=True, foot=True, pts=(), obstacle_x=None):
        self.rospy.t += dt
        if scan: self.scan(obstacle_x)
        if image: self.image()
        if foot: self.foot(pts)
        return self.cmd()

    def warm_up(self):
        for _ in range(6):
            v = self.tick()
        return v

    # --- tests
    def test_starts_unhealthy_then_drives(self):
        self.assertEqual(self.tick(), 0.0)            # nothing proven healthy yet
        self.assertGreater(self.warm_up(), 0.0)

    def test_lidar_dropout_is_detected(self):
        self.assertGreater(self.warm_up(), 0.0)
        for _ in range(8):                            # LiDAR stops publishing entirely
            v = self.tick(scan=False)
        self.assertIn('lidar no data', self.rospy.pubs['/verifier_status'][-1])
        self.assertIn('CAMERA_ONLY', self.rospy.pubs['/verifier_status'][-1])

    def test_camera_dropout_caps_speed(self):
        self.assertGreater(self.warm_up(), 0.0)
        for _ in range(6):
            v = self.tick(image=False, foot=False)
        self.assertLessEqual(v, 0.3 + 1e-9)
        self.assertIn('LIDAR_ONLY', self.rospy.pubs['/verifier_status'][-1])

    def test_detector_dropout_is_detected_while_images_flow(self):
        self.assertGreater(self.warm_up(), 0.0)
        for _ in range(6):
            v = self.tick(foot=False)                 # images fine, detector silent
        self.assertLessEqual(v, 0.3 + 1e-9)
        self.assertIn('detector no data', self.rospy.pubs['/verifier_status'][-1])

    def test_low_obstacle_stops_and_latch_reset(self):
        self.warm_up()
        self.assertEqual(self.tick(pts=[(0.40, 0.0)]), 0.0)
        for _ in range(10):                           # obstacle vanishes inside blind zone
            v = self.tick(pts=[])
        self.assertEqual(v, 0.0)
        self.assertIn('latched', self.rospy.pubs['/verifier_status'][-1])
        self.rospy.subs['/verifier_reset'](None)
        out = [self.tick(pts=[]) for _ in range(4)]
        self.assertGreater(out[-1], 0.0)

    def test_silent_behaviour_layer_gives_stop(self):
        self.assertGreater(self.warm_up(), 0.0)
        self.rospy.t += 0.1
        n = len(self.rospy.pubs['/cmd_verified'])
        self.rospy.timer(None)                        # candidate is recent: the timer stays quiet
        self.assertEqual(len(self.rospy.pubs['/cmd_verified']), n)
        self.rospy.t += 0.5
        self.rospy.timer(None)
        self.assertEqual(self.rospy.pubs['/cmd_verified'][-1].linear.x, 0.0)
        self.assertIn('no candidate', self.rospy.pubs['/verifier_status'][-1])

    def test_late_detector_result_is_no_heartbeat(self):
        self.assertGreater(self.warm_up(), 0.0)
        for _ in range(6):
            self.rospy.t += 0.1
            self.scan(); self.image(); self.foot(late=0.8)
            v = self.cmd()
        self.assertLessEqual(v, 0.3 + 1e-9)
        self.assertIn('detector no data', self.rospy.pubs['/verifier_status'][-1])

    def test_bad_parameters_refused(self):
        for ns, key, val in (('~verifier', 'cam_bad_policy', 'Stop'), ('~vehicle', 'front_offest', 0.2),
                             ('~vehicle', 'brake_decel', -1.5), ('~health', 'lum_low', 3)):
            self.rospy.params = {ns: {key: val}}
            self.assertRaises(ValueError, self.mod.Node)
        self.rospy.params = {'~vehicle': {'lidar_yaw_deg': 180}, '~verifier': {'cmd_timeout': 0.2}}
        self.assertAlmostEqual(self.mod.Node().p.lidar_yaw, math.pi)

    def test_image_buffer_is_large(self):
        self.assertGreater(self.rospy.buff['/camera/image_raw'], 5000000)

    def test_status_carries_sensor_stamps(self):
        self.warm_up()
        s = self.rospy.pubs['/verifier_status'][-1]
        for k in ('scan_t=', 'img_t=', 'det_t=', 'n_lidar=360'):
            self.assertIn(k, s)

    def test_inplane_obstacle_stops(self):
        self.warm_up()
        v = [self.tick(obstacle_x=0.6) for _ in range(3)][-1]
        self.assertEqual(v, 0.0)


if __name__ == '__main__':
    unittest.main()
