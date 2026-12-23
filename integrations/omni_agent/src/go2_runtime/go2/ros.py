"""rclpy implementations of Go2Link and TelemetrySource.  Imported only when ROS is selected.

The control link owns the AI velocity publisher. PCT localization and goal tracking
are handled separately by navigation/pct.py.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time

from ..safety.readiness import STOPPED_YAW_RATE_RAD_S, Telemetry
from .link import ModeReply
from .status import Go2Status
from .stride import StrideOdometer

STILL_JOINT_VELOCITY_RAD_S = 0.5
TELEMETRY_POLL_S = 0.02   # /joint_states' own period; the 200 Hz IMU is sampled at this rate, not followed

log = logging.getLogger(__name__)


def spin_quietly(executor):
    """executor.spin() for a daemon thread; the context shutting down at exit is the normal way out."""
    from rclpy.executors import ExternalShutdownException
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


# Fast DDS sends to a participant on the same host through shared memory, and the segments are only
# writable by the user that created them: go2_node runs as root and this adapter as a service user, so
# discovery works but no data arrives.  Use UDP only for this process (unitree-go2 is left as it is);
# a site can still point FASTRTPS_DEFAULT_PROFILES_FILE at its own profile from the setup script.
UDP_PROFILE = os.path.join(os.path.dirname(__file__), 'fastdds_udp.xml')


def use_udp_transport(environ=os.environ):
    if environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp') == 'rmw_fastrtps_cpp':
        environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', UDP_PROFILE)


def init(domain_id=None):
    """rclpy.init once per process; `domain_id` overrides ROS_DOMAIN_ID (the go2 launch sets one per robot)."""
    import rclpy
    if not rclpy.ok():
        use_udp_transport()
        rclpy.init(domain_id=domain_id)


def _spin_in_thread(node, name):
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=spin_quietly, args=(executor,), name=name, daemon=True)
    thread.start()
    return executor


def take(subscription):
    """The next queued message of a subscription, or None: what an rclpy executor does once the
    subscription is ready, without the executor."""
    with subscription.handle:
        taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
    return None if taken is None else taken[0]


def domain_id(node):
    """DDS domain this process joined: the rclpy context's, else what rcl reads (ROS_DOMAIN_ID, unset = 0)."""
    try:
        return int(node.context.get_domain_id())
    except Exception:
        value = os.environ.get('ROS_DOMAIN_ID', '').strip()
        return int(value) if value.isdigit() else 0


class RosGo2:
    """/go2/status subscriber, /go2/set_mode client and the AI velocity publisher.

    /go2/status is std_msgs/String with a JSON body, published
    at 5 Hz with RELIABLE + TRANSIENT_LOCAL depth 1; the subscription matches that QoS so a
    late joiner gets the last snapshot at once.  A body that does not parse is dropped and
    counted (`malformed`); the status then simply goes stale.
    """

    def __init__(self, topics, clock=time.monotonic, node_name='go2_runtime', set_mode_timeout_s=1.0):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        from unitree_go2.srv import SetMode
        from unitree_go2.msg import AgentFollow, FollowVelocity
        self.clock, self._lock, self._status = clock, threading.Lock(), None
        self.set_mode_timeout_s = float(set_mode_timeout_s)
        self.malformed = 0
        self.node = rclpy.create_node(node_name)
        self.ros_domain_id = domain_id(self.node)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self._subscription = self.node.create_subscription(String, topics.status, self._on_status, latched)
        self._client = self.node.create_client(SetMode, topics.set_mode)
        self._request_type, self._twist_type = SetMode.Request, Twist
        # Only the AI input. /cmd_vel belongs to the existing navigation controller.
        self._publishers = {'ai_agent': self.node.create_publisher(Twist, topics.ai_agent_velocity, 10)}
        self._follow_type = AgentFollow
        self._follow_sample = None
        self._follow_pub = self.node.create_publisher(AgentFollow, '/go2/person_follow/agent', 1)
        self._follow_sub = self.node.create_subscription(
            FollowVelocity, '/go2/person_follow/cmd_vel', self._on_follow,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._follow_error = (-math.inf, '')
        self._follow_error_sub = self.node.create_subscription(
            String, '/go2/person_follow/error', self._on_follow_error, 1)
        self._executor = _spin_in_thread(self.node, 'rclpy-go2')

    def _on_follow(self, msg):
        self._follow_sample = msg

    def _on_follow_error(self, msg):
        self._follow_error = (self.clock(), msg.data)

    def follow_error(self, since):
        """What the follow service last reported (camera, model, navigation), if it did so after `since`."""
        at, text = self._follow_error
        return text if at >= since else ''

    def follow_sample(self, session):
        msg = self._follow_sample
        if not session or msg is None or msg.start_ns != session:
            return None
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        observation = msg.observation_ns or stamp
        if not session <= observation <= stamp:
            return None
        age = (self.node.get_clock().now().nanoseconds - observation) / 1e9
        v = msg.twist
        return msg, (v.linear.x, v.linear.y, v.angular.z), age

    def send_follow(self, ticket, enable, sample=None, velocity=None):
        # Never restamp the camera observation or the original velocity.
        request = self._follow_type()
        request.ticket, request.enable = ticket, enable
        request.stamp_ns = self.node.get_clock().now().nanoseconds
        if sample is not None:
            command = request.command
            command.header, command.start_ns = sample.header, sample.start_ns
            command.observation_ns = sample.observation_ns
            command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = velocity
        self._follow_pub.publish(request)

    def _on_status(self, msg):
        try:
            status = Go2Status.from_json(msg.data, self.clock())
        except ValueError:
            with self._lock:
                self.malformed += 1
            return
        with self._lock:
            self._status = status

    def status(self):
        with self._lock:
            return self._status

    def set_mode(self, mode):
        """Blocks the caller until the reply, at most set_mode_timeout_s: the body/1 loop calls this inline, so a
        go2 node that does not answer must not hold it up.  No reply means the node may have taken the request:
        it comes back unknown, and an action start keeps supervising it (see Output.mode)."""
        if not self._client.service_is_ready():
            return ModeReply(False, 'set_mode_service_unavailable')
        request = self._request_type()
        request.mode = mode
        future = self._client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.set_mode_timeout_s):
            return ModeReply(False, 'set_mode_timeout', unknown=True)
        result = future.result()
        if result is None:
            return ModeReply(False, 'set_mode_failed', unknown=True)
        return ModeReply(bool(result.accepted), str(result.message))

    def send_velocity(self, source, vx, vy, yaw):
        publisher = self._publishers.get(source)
        if publisher is None:
            return
        msg = self._twist_type()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(yaw)
        publisher.publish(msg)

    def close(self):
        import rclpy
        self._executor.shutdown()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class RosTelemetry:
    """Joint and IMU freshness plus the IMU heading from the go2 node.

    The heading is the yaw of the orientation the go2 node publishes with every
    IMU frame, so turns and straight walks need no localization.  There is no world
    pose yet (pose None): distances come from the leg-stride odometer.

    The node is not spun by an executor.  body_imu comes at 200 Hz, and an rclpy executor
    spent about a third of a K3 core handing every frame to Python,
    while the consumers are the 20 Hz body loop and the stopped check.  One thread polls
    instead, at the /joint_states rate: every joint frame (the stride odometer adds up the
    steps between them) and the newest IMU frame, whose subscription keeps one sample so
    the middleware drops the older ones before Python sees them.
    """

    def __init__(self, topics, clock=time.monotonic, node_name='go2_runtime_telemetry'):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Imu, JointState
        self.clock, self._lock = clock, threading.Lock()
        self._joints_at, self._imu_at, self._imu_ok = -math.inf, -math.inf, False
        self._heading, self._heading_at = None, -math.inf
        self._joint_speed, self._yaw_rate, self._stable_since = math.inf, math.inf, None
        self.stride = StrideOdometer()
        self.node = rclpy.create_node(node_name)
        self._joints = self.node.create_subscription(
            JointState, topics.joint_states, self._on_joints, qos_profile_sensor_data
        )
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._imu = self.node.create_subscription(Imu, topics.body_imu, self._on_imu, newest)
        self._ok, self._closing, self.poll_failures = rclpy.ok, threading.Event(), 0
        self._thread = threading.Thread(target=self._poll, name='rclpy-telemetry', daemon=True)
        self._thread.start()

    def poll_once(self):
        """Hand what the two subscriptions have queued to their callbacks; returns the number of messages."""
        count = 0
        for subscription, callback in ((self._joints, self._on_joints), (self._imu, self._on_imu)):
            while (msg := take(subscription)) is not None:
                callback(msg)
                count += 1
        return count

    def _poll(self):
        due = time.monotonic()
        while True:
            due = max(due + TELEMETRY_POLL_S, time.monotonic())   # after a stall: carry on from now, no burst
            if self._closing.wait(max(0.0, due - time.monotonic())):
                return
            try:
                self.poll_once()
            except Exception:
                if self._closing.is_set() or not self._ok():   # the context shutting down at exit is the normal way out
                    return
                # Feedback now goes stale, which readiness reports; say why once and keep trying.
                self.poll_failures += 1
                if self.poll_failures == 1:
                    log.exception('telemetry poll failed; joint and IMU feedback goes stale until it works again')

    def _on_joints(self, msg):
        now = self.clock()
        speeds = [abs(v) for v in msg.velocity if math.isfinite(v)]
        with self._lock:
            self._joints_at = now
            self._joint_speed = max(speeds) if speeds else math.inf
            self.stride.update(msg.name, msg.position, now)
            self._track_stillness(now)

    @staticmethod
    def yaw_of(q):
        """Yaw of a (w, x, y, z) orientation, or None when the node published no usable orientation."""
        if not all(math.isfinite(v) for v in (q.w, q.x, q.y, q.z)):
            return None
        norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z
        if not 0.25 <= norm <= 4.0:   # all-zero means "no orientation"; anything far from unit is garbage
            return None
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_imu(self, msg):
        now = self.clock()
        values = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                  msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        heading = self.yaw_of(msg.orientation)
        with self._lock:
            self._imu_at, self._imu_ok = now, all(math.isfinite(v) for v in values)
            self._yaw_rate = msg.angular_velocity.z
            if heading is not None:
                self._heading, self._heading_at = heading, now
            self._track_stillness(now)

    def _track_stillness(self, now):
        still = self._joint_speed < STILL_JOINT_VELOCITY_RAD_S and abs(self._yaw_rate) < STOPPED_YAW_RATE_RAD_S
        if not still:
            self._stable_since = None
        elif self._stable_since is None:
            self._stable_since = now

    def snapshot(self, now):
        with self._lock:
            still = self._joint_speed < STILL_JOINT_VELOCITY_RAD_S
            return Telemetry(None, -math.inf,
                             self._imu_at, self._imu_ok, self._joints_at,
                             0.0 if still else 1.0, self._yaw_rate if math.isfinite(self._yaw_rate) else 0.0,
                             self._stable_since, heading_rad=self._heading, heading_at=self._heading_at,
                             stride_distance_m=self.stride.distance_m, stride_at=self.stride.at)

    def close(self):
        self._closing.set()
        self._thread.join(timeout=1.0)
        self.node.destroy_node()
