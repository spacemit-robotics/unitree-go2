"""RosGo2 and RosTelemetry against stub rclpy modules: subscription types/QoS, the JSON path and the
telemetry poll, without ROS installed."""
import json
import math
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

from go2_runtime.go2.fake import FakeGo2


class _Handle:
    """rclpy's subscription handle as the executor uses it: a context manager around take_message, which
    returns (message, info) or None.  The queue is a keep-last history of the subscription's depth."""

    def __init__(self, depth):
        self.queue, self.depth, self.error = [], depth, None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def put(self, msg):
        self.queue.append(msg)
        del self.queue[:-self.depth]

    def take_message(self, msg_type, raw):
        if self.error is not None:
            raise self.error
        return (self.queue.pop(0), None) if self.queue else None


class _Subscription:
    def __init__(self, msg_type, qos):
        self.msg_type, self.raw = msg_type, False
        self.handle = _Handle(qos['depth'] if isinstance(qos, dict) else 1)


class _Node:
    def __init__(self, name, domain):
        self.name, self.subscriptions = name, []
        self.context = types.SimpleNamespace(get_domain_id=lambda: domain)

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((msg_type, topic, callback, qos))
        return _Subscription(msg_type, qos)

    def create_client(self, *args):
        return None

    def create_publisher(self, *args):
        return None

    def destroy_node(self):
        pass


class _Executor:
    nodes = []

    def add_node(self, node):
        _Executor.nodes.append(node.name)

    def spin(self):
        pass

    def shutdown(self):
        pass


def stub_ros(domain):
    qos = types.ModuleType('rclpy.qos')
    qos.QoSProfile = lambda **kw: dict(kw)
    qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE='reliable', BEST_EFFORT='best_effort')
    qos.qos_profile_sensor_data = dict(depth=5, reliability='best_effort')
    qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL='transient_local')
    executors = types.ModuleType('rclpy.executors')
    executors.SingleThreadedExecutor = _Executor
    executors.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
    rclpy = types.ModuleType('rclpy')
    rclpy.ok, rclpy.init, rclpy.shutdown = (lambda: True), (lambda **kw: None), (lambda: None)
    rclpy.create_node = lambda name: _Node(name, domain)
    std = types.ModuleType('std_msgs.msg')
    std.String = type('String', (), {})
    geometry = types.ModuleType('geometry_msgs.msg')
    geometry.Twist = type('Twist', (), {})
    sensor = types.ModuleType('sensor_msgs.msg')
    sensor.Imu, sensor.JointState = type('Imu', (), {}), type('JointState', (), {})
    srv = types.ModuleType('unitree_go2.srv')
    msg = types.ModuleType('unitree_go2.msg')
    msg.AgentFollow, msg.FollowVelocity = type('AgentFollow', (), {}), type('FollowVelocity', (), {})
    srv.SetMode = type('SetMode', (), {'Request': type('Request', (), {})})
    return {'rclpy': rclpy, 'rclpy.qos': qos, 'rclpy.executors': executors, 'std_msgs': types.ModuleType('std_msgs'),
            'std_msgs.msg': std, 'geometry_msgs': types.ModuleType('geometry_msgs'), 'geometry_msgs.msg': geometry,
            'sensor_msgs': types.ModuleType('sensor_msgs'), 'sensor_msgs.msg': sensor,
            'unitree_go2': types.ModuleType('unitree_go2'), 'unitree_go2.srv': srv, 'unitree_go2.msg': msg}


JOINTS = [f'{leg}_{part}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for part in ('hip', 'thigh', 'calf')]


def joint_frame(thigh, velocity=0.0):
    return types.SimpleNamespace(name=JOINTS, position=[0.0, thigh, -1.5] * 4, velocity=[velocity] * 12)


def imu_frame(yaw, yaw_rate=0.0):
    vector = lambda z=0.0: types.SimpleNamespace(x=0.0, y=0.0, z=z)   # noqa: E731
    orientation = types.SimpleNamespace(w=math.cos(yaw / 2), x=0.0, y=0.0, z=math.sin(yaw / 2))
    return types.SimpleNamespace(
        orientation=orientation, angular_velocity=vector(yaw_rate), linear_acceleration=vector(9.8)
    )


class RosGo2Tests(unittest.TestCase):
    def test_json_status_subscription(self):
        with mock.patch.dict(sys.modules, stub_ros(domain=1)):
            from go2_runtime.config import Topics
            from go2_runtime.go2.ros import RosGo2
            link = RosGo2(Topics(), clock=lambda: 42.0)
        msg_type, topic, callback, qos = link.node.subscriptions[0]
        self.assertEqual((msg_type.__name__, topic), ('String', '/go2/status'))
        self.assertEqual(qos, dict(depth=1, reliability='reliable', durability='transient_local'))
        self.assertEqual(link.ros_domain_id, 1)
        self.assertIsNone(link.status())
        body = json.dumps(FakeGo2()._fields())
        callback(types.SimpleNamespace(data=body))
        self.assertEqual((link.status().mode, link.status().received_at), ('passive', 42.0))
        callback(types.SimpleNamespace(data='{"mode": "walk"}'))
        self.assertEqual((link.malformed, link.status().mode), (1, 'passive'), 'a bad body is counted and dropped')



class RosTelemetryTests(unittest.TestCase):
    def telemetry(self, clock):
        """A RosTelemetry whose own poll thread stays parked, so the test decides when a poll happens."""
        from go2_runtime.go2 import ros
        modules = mock.patch.dict(sys.modules, stub_ros(domain=1))
        modules.start()
        self.addCleanup(modules.stop)
        period = mock.patch.object(ros, 'TELEMETRY_POLL_S', 3600.0)
        period.start()
        self.addCleanup(period.stop)
        from go2_runtime.config import Topics
        telemetry = ros.RosTelemetry(Topics(), clock=clock)
        self.addCleanup(telemetry.close)
        return telemetry

    def test_one_poll_takes_every_joint_frame_and_the_newest_imu_frame(self):
        """200 Hz of IMU must not reach Python frame by frame: the subscription keeps one sample and no
        executor spins."""
        _Executor.nodes.clear()
        telemetry = self.telemetry(lambda: 7.0)
        (joint_type, joint_topic, _, joint_qos), (imu_type, imu_topic, _, imu_qos) = telemetry.node.subscriptions
        self.assertEqual((joint_type.__name__, joint_topic, joint_qos['depth']), ('JointState', '/joint_states', 5))
        self.assertEqual((imu_type.__name__, imu_topic), ('Imu', '/go2/body_imu'))
        self.assertEqual(imu_qos, dict(depth=1, reliability='best_effort'))
        self.assertEqual(_Executor.nodes, [], 'an executor would wake Python for every IMU frame')
        for thigh in (0.80, 0.85, 0.90):
            telemetry._joints.handle.put(joint_frame(thigh))
        for yaw in (0.1, 0.2, 0.3, 0.4):
            telemetry._imu.handle.put(imu_frame(yaw, yaw_rate=0.5))
        self.assertEqual(telemetry.poll_once(), 4, 'three joint frames and the last of four IMU frames')
        got = telemetry.snapshot(7.0)
        self.assertEqual((got.joints_at, got.imu_at, got.imu_ok, got.heading_at), (7.0, 7.0, True, 7.0))
        self.assertAlmostEqual(got.heading_rad, 0.4)
        self.assertAlmostEqual(got.yaw_rate_rad_s, 0.5)
        self.assertGreater(got.stride_distance_m, 0.0, 'the steps between all three joint frames are counted')
        self.assertEqual(telemetry.poll_once(), 0)

    def test_feedback_goes_stale_when_no_new_frame_arrives(self):
        now = [10.0]
        telemetry = self.telemetry(lambda: now[0])
        telemetry._joints.handle.put(joint_frame(0.8))
        telemetry._imu.handle.put(imu_frame(0.0))
        telemetry.poll_once()
        now[0] = 11.0
        self.assertEqual(telemetry.poll_once(), 0)
        got = telemetry.snapshot(11.0)
        self.assertEqual(
            (got.joints_at, got.imu_at, got.heading_at), (10.0, 10.0, 10.0), "a poll without a frame is not feedback"
        )

    def test_stopped_needs_still_joints_and_no_turning_at_the_poll_rate(self):
        now = [20.0]
        telemetry = self.telemetry(lambda: now[0])
        telemetry._joints.handle.put(joint_frame(0.8))
        telemetry._imu.handle.put(imu_frame(0.0))
        telemetry.poll_once()
        self.assertEqual(telemetry.snapshot(20.0).stable_since, 20.0)
        now[0] = 20.02
        telemetry._imu.handle.put(imu_frame(0.0, yaw_rate=0.3))
        telemetry.poll_once()
        self.assertIsNone(telemetry.snapshot(20.02).stable_since, 'turning: the settle time starts over')

    def test_a_failing_poll_is_logged_once_and_ends_with_the_context(self):
        from go2_runtime.go2 import ros
        telemetry = self.telemetry(lambda: 0.0)
        failures = []

        def fail(msg_type, raw):
            failures.append(1)
            if len(failures) == 3:
                telemetry._ok = lambda: False   # rclpy.shutdown() at exit: the next failure is the way out
            raise RuntimeError('take failed')

        telemetry._joints.handle.take_message = fail
        with mock.patch.object(ros, 'TELEMETRY_POLL_S', 0.0), self.assertLogs(ros.log, 'ERROR') as logs:
            telemetry._poll()
        self.assertEqual((len(failures), telemetry.poll_failures, len(logs.records)), (3, 2, 1))


class TransportTests(unittest.TestCase):
    def test_fast_dds_uses_udp_unless_the_site_says_otherwise(self):
        """go2_node runs as root and the runtime as omni-agent: shared memory between them carries no data."""
        from go2_runtime.go2 import ros
        self.assertIn('<useBuiltinTransports>false</useBuiltinTransports>', Path(ros.UDP_PROFILE).read_text())
        env = {}
        ros.use_udp_transport(env)
        self.assertEqual(env, {'FASTRTPS_DEFAULT_PROFILES_FILE': ros.UDP_PROFILE})
        env = {'FASTRTPS_DEFAULT_PROFILES_FILE': '/etc/site.xml'}
        ros.use_udp_transport(env)
        self.assertEqual(env['FASTRTPS_DEFAULT_PROFILES_FILE'], '/etc/site.xml')
        env = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}
        ros.use_udp_transport(env)
        self.assertNotIn('FASTRTPS_DEFAULT_PROFILES_FILE', env)

if __name__ == '__main__':
    unittest.main()
