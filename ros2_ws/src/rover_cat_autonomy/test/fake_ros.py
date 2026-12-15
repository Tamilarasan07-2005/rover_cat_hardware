"""Minimal stand-in for rclpy + the message packages the nodes use (test only).

Lets the four nodes run in-process without ROS: publishers deliver straight to
subscribers on the same topic, timers are stepped by hand with a simulated
clock.  Only the API surface the nodes touch is implemented.
"""
import sys
import types


class _Obj:
    _fields = {}

    def __init__(self, **kw):
        for k, f in self._fields.items():
            setattr(self, k, f() if callable(f) else f)
        for k, v in kw.items():
            setattr(self, k, v)


def msg(name, **fields):
    return type(name, (_Obj,), {'_fields': fields})


Time = msg('Time', sec=0, nanosec=0)
Header = msg('Header', stamp=Time, frame_id='')
Vector3 = msg('Vector3', x=0.0, y=0.0, z=0.0)
Point = msg('Point', x=0.0, y=0.0, z=0.0)
Quaternion = msg('Quaternion', x=0.0, y=0.0, z=0.0, w=1.0)
Pose = msg('Pose', position=Point, orientation=Quaternion)
PoseWithCov = msg('PoseWithCovariance', pose=Pose, covariance=lambda: [0.0] * 36)
TwistMsg = msg('Twist', linear=Vector3, angular=Vector3)
TwistWithCov = msg('TwistWithCovariance', twist=TwistMsg, covariance=lambda: [0.0] * 36)
Transform = msg('Transform', translation=Vector3, rotation=Quaternion)

std_msgs = types.ModuleType('std_msgs.msg')
std_msgs.String = msg('String', data='')
std_msgs.Float64 = msg('Float64', data=0.0)
geometry_msgs = types.ModuleType('geometry_msgs.msg')
geometry_msgs.Twist = TwistMsg
geometry_msgs.PoseWithCovarianceStamped = msg('PoseWithCovarianceStamped', header=Header, pose=PoseWithCov)
geometry_msgs.TransformStamped = msg('TransformStamped', header=Header, child_frame_id='', transform=Transform)
geometry_msgs.PoseStamped = msg('PoseStamped', header=Header, pose=Pose)
nav_msgs = types.ModuleType('nav_msgs.msg')
nav_msgs.Odometry = msg('Odometry', header=Header, child_frame_id='', pose=PoseWithCov, twist=TwistWithCov)
MapMeta = msg('MapMetaData', resolution=0.0, width=0, height=0, origin=Pose)
nav_msgs.OccupancyGrid = msg('OccupancyGrid', header=Header, info=MapMeta, data=list)
nav_msgs.Path = msg('Path', header=Header, poses=list)
sensor_msgs = types.ModuleType('sensor_msgs.msg')
sensor_msgs.Image = msg('Image', header=Header, height=0, width=0, encoding='', is_bigendian=0, step=0, data=b'')
sensor_msgs.CameraInfo = msg('CameraInfo', header=Header, width=0, height=0, k=lambda: [0.0] * 9)
sensor_msgs.Imu = msg('Imu', header=Header, angular_velocity=Vector3)
std_srvs = types.ModuleType('std_srvs.srv')
Trigger = types.SimpleNamespace(Request=msg('TriggerRequest'),
                                Response=msg('TriggerResponse', success=False, message=''))
std_srvs.Trigger = Trigger


class Bus:
    def __init__(self):
        self.subs = {}
        self.last = {}
        self.services = {}
        self.timers = []
        self.t = 0.0
        self.tf = []

    def publish(self, topic, m):
        self.last[topic] = m
        for cb in list(self.subs.get(topic, [])):
            cb(m)

    def step_timers(self, t):
        self.t = t
        for tm in self.timers:
            if t + 1e-9 >= tm['next']:
                tm['next'] = t + tm['period']
                tm['cb']()


BUS = Bus()


class _Param:
    def __init__(self, v):
        self.value = v


class _Logger:
    def __init__(self, name):
        self.name = name
        self.lines = []

    def _log(self, lvl, s, **kw):
        self.lines.append((lvl, s))
        if lvl != 'info' or '--verbose' in sys.argv:
            print('[%s][%s] %s' % (lvl, self.name, s))

    def info(self, s, **kw):
        self._log('info', s)

    def warn(self, s, **kw):
        self._log('warn', s)

    warning = warn

    def error(self, s, **kw):
        self._log('error', s)


class _Now:
    def __init__(self, t):
        self.t = t
        self.nanoseconds = int(t * 1e9)

    def __sub__(self, o):
        return _Now(self.t - o.t)

    def to_msg(self):
        return Time(sec=int(self.t), nanosec=int((self.t % 1) * 1e9))


class _Clock:
    def now(self):
        return _Now(BUS.t)


class _Pub:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, m):
        BUS.publish(self.topic, m)

    def get_subscription_count(self):
        return len(BUS.subs.get(self.topic, []))


class Node:
    def __init__(self, name):
        self._name = name
        self._params = {}
        self._logger = _Logger(name)
        OVERRIDES = getattr(sys.modules[__name__], 'PARAM_OVERRIDES', {})
        self._over = OVERRIDES.get(name, {})

    def declare_parameter(self, n, v=None):
        self._params[n] = self._over.get(n, v)

    def get_parameter(self, n):
        return _Param(self._params[n])

    def create_subscription(self, typ, topic, cb, qos):
        BUS.subs.setdefault(topic, []).append(cb)

    def create_publisher(self, typ, topic, qos):
        return _Pub(topic)

    def create_service(self, typ, name, cb):
        BUS.services[name] = (typ, cb)

    def create_timer(self, period, cb):
        BUS.timers.append({'period': period, 'cb': cb, 'next': 0.0})

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return _Clock()

    def destroy_node(self):
        pass


class TransformBroadcaster:
    def __init__(self, node):
        pass

    def sendTransform(self, tf):
        BUS.tf.append(tf)


class _Enum:
    BEST_EFFORT = RELIABLE = KEEP_LAST = TRANSIENT_LOCAL = VOLATILE = 0


def install():
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda *a, **k: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: None
    rclpy.spin = lambda n: None
    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = Node
    qos = types.ModuleType('rclpy.qos')
    qos.QoSProfile = lambda **k: k
    qos.ReliabilityPolicy = qos.HistoryPolicy = qos.DurabilityPolicy = _Enum
    rclpy.node, rclpy.qos = node_mod, qos
    tf2 = types.ModuleType('tf2_ros')
    tf2.TransformBroadcaster = TransformBroadcaster
    mods = {'rclpy': rclpy, 'rclpy.node': node_mod, 'rclpy.qos': qos, 'tf2_ros': tf2,
            'std_msgs': types.ModuleType('std_msgs'), 'std_msgs.msg': std_msgs,
            'geometry_msgs': types.ModuleType('geometry_msgs'), 'geometry_msgs.msg': geometry_msgs,
            'nav_msgs': types.ModuleType('nav_msgs'), 'nav_msgs.msg': nav_msgs,
            'sensor_msgs': types.ModuleType('sensor_msgs'), 'sensor_msgs.msg': sensor_msgs,
            'std_srvs': types.ModuleType('std_srvs'), 'std_srvs.srv': std_srvs}
    sys.modules.update(mods)
    return BUS
