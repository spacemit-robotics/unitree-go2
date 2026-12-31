# SPDX-License-Identifier: Apache-2.0
"""Optional Go2 web navigation manager, independent of the control process."""

import base64
import hashlib
import json
import math
import os
import re
import secrets
import shutil
import signal
import socket
import stat
import subprocess as sp
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from go2_mapping import OfflineMap, SiteMaps, write_json
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as Route
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger

now = time.monotonic
cfg = json.loads(Path(os.environ["GO2_SITE_CONFIG"]).read_text())
sdk = Path(cfg["sdk"])
maps = SiteMaps(cfg["root"], sdk, cfg)
BODY_FILE = Path("/etc/unitree-go2-agent/body.json")
body = json.loads(BODY_FILE.read_text())
cv2.setNumThreads(1)


def require(test, reason):
    if not test:
        raise ValueError(reason)


def operator(command, name=None):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(4)
        s.connect(body["operator_socket"])
        req = {"cmd": command}
        if name is not None:
            req.update(name=name)
        s.sendall(json.dumps(req).encode() + b"\n")
        answer = json.loads(s.makefile().readline(1024 * 128))
    require(answer.get("ok"), answer.get("message", "Agent 未就绪"))
    return answer.get("state", {})


def robot():
    with urlopen("http://127.0.0.1:8082/api/status", timeout=2) as r:
        data = json.load(r)
    require(data["connected"] and data["robot"] == cfg["robot"], "本机运控未连接")
    return data


def active(unit):
    return (
        sp.run(
            ["systemctl", "is-active", "--quiet", unit], check=False, timeout=4
        ).returncode
        == 0
    )


def still(d):
    return all(abs(v) < 0.001 for v in d["velocity"] + d["axes"])


def guard(mode=None):
    """Check the live mode without ever changing it or requesting a gait."""
    d = robot()
    require(not d.get("network_switching"), "正在切换网络")
    require(
        still(d) and not d["person_follow_preview"] and not d["person_follow_enabled"],
        "请先停稳并退出跟随",
    )
    ai, nav = d["ai_agent_enabled"], d["navigation_enabled"]
    if mode in ("agent", "both", "nav"):
        want_ai = mode != "nav"
        require(
            ai == want_ai and nav != want_ai,
            "请先在第 3 页切到" + (" AI 档" if want_ai else "导航档"),
        )
        b = bridge.base
        require(
            now() - bridge.base_time < 0.5
            and b.get("robot") == cfg["robot"]
            and d.get("control_source") == b.get("control_source") == "web"
            and b.get("ai_agent_enabled") == ai
            and b.get("navigation_enabled") == nav
            and b.get("mode") == "walk"
            and b.get("imu_valid")
            and not b.get("calibration_active")
            and not b.get("protective_crouch")
            and not b.get("startup_pose_invalid"),
            "请等档位生效，并检查网页控制权和运控状态",
        )
    else:
        require(not ai and not nav, "请先接管，退出 AI 和导航档并停稳")
    return d


def image(points):
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        raise ValueError("点云为空")
    left, bottom = np.floor(points[:, :2].min(axis=0)) - 1
    right, top = np.ceil(points[:, :2].max(axis=0)) + 1
    res = max((right - left) / 960, (top - bottom) / 800, 0.035)
    height, width = (
        int(np.ceil((top - bottom) / res)),
        int(np.ceil((right - left) / res)),
    )
    px = ((points[:, 0] - left) / res).astype(int)
    py = ((top - points[:, 1]) / res).astype(int)
    z = points[:, 2]
    floor = float(np.percentile(z, 5))
    use = z < floor + 2.35
    grid = np.full((height, width), -1, np.float32)
    np.maximum.at(grid, (py[use], px[use]), np.clip(z[use] - floor, 0, 2.3))
    out = np.zeros((height, width, 3), np.uint8)
    occupied = grid >= 0
    out[:] = [27, 20, 9]
    out[occupied] = np.array([97, 79, 33]) + grid[occupied, None] * np.array(
        [64, 68, 73]
    )
    return cv2.imencode(".png", out)[1].tobytes(), [
        float(left),
        float(top),
        float(res),
        width,
        height,
    ]


def load_cloud(key):
    p = maps.cloud(key)
    raw = p.read_bytes()
    header, sep, data = raw.partition(b"DATA binary\n")
    require(
        sep and b"FIELDS x y z" in header and len(data) % 12 == 0, "需要 xyz 二进制 PCD"
    )
    return image(np.frombuffer(data, dtype="<f4").reshape(-1, 3))


def position(msg):
    p = msg.pose.pose
    q = p.orientation
    return [
        p.position.x,
        p.position.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    ]


class Bridge(Node):
    def __init__(self):
        super().__init__("go2_web_navigation")
        self.lock = threading.RLock()
        self.mode = "off"
        self.base = {}
        self.base_time = 0
        self.goal_pub = None
        self.velocity_pub = None
        self.last_frame = 0
        self.frame_lock = threading.Lock()
        self.reset()
        fast = qos_profile_sensor_data
        last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def sub(typ, name, cb, qos=fast):
            self.create_subscription(typ, name, cb, qos)

        sub(String, "/go2/status", self.control, last)
        sub(String, "/navigation/localization_state", self.loc)
        sub(String, "/vio/tracking_mode", self.tracking)
        sub(String, "/navigation/global_route_status", self.result, last)
        sub(Route, "/navigation/global_path", self.path, last)
        sub(Route, "/navigation/initial_path", self.planner_path, last)
        sub(Odometry, "/planning/body_odom", self.planner_pose)
        sub(Odometry, "/navigation/map_odom", self.odom)
        sub(Odometry, "/vio/pose/image", self.vio)
        sub(PointCloud2, "/esdf/colored_pointcloud", self.cloud)
        self.build_task = None
        sub(String, "/replay/control_state", self.replay_progress)
        self.vel_sub = self.create_subscription(
            Twist,
            "/go2/web_nav/velocity",
            self.velocity,
            QoSProfile(depth=1, reliability=fast.reliability),
        )
        self.snap = self.create_client(Trigger, "/go2_runtime/camera/snapshot")
        self.create_timer(0.05, self.watchdog)

    def replay_progress(self, msg):
        task = self.build_task
        if task is not None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(data, dict):
                task.progress(data)

    def reset(self):
        self.armed = False
        self.goal_id = ""
        self.reason = ""
        self.loc_state = "等待定位"
        self.generation = ""
        self.tracking_mode = "等待图像"
        self.loc_time = self.track_time = self.pose_time = self.since = 0
        self.pos = None
        self.route = []
        self.report = {}
        self.clear_since = None
        self.clear_stamp = 0
        self.empty_path = False
        self.cleared_id = None
        self.trail = []
        self.surface = None
        self.surface_id = 0
        self.last_frame = 0
        self.distance = 0.0
        self.vel_stamp = 0
        self.command_at = 0
        self.vio_frames = 0

    def select(self, mode):
        with self.lock:
            self.disarm("切换服务")
            if self.goal_pub is not None:
                self.destroy_publisher(self.goal_pub)
                self.destroy_publisher(self.velocity_pub)
                self.goal_pub = self.velocity_pub = None
            self.reset()
            self.mode = mode
            if mode == "nav":
                self.goal_pub = self.create_publisher(
                    PoseStamped, "/go2/web_nav/goal", 1
                )
                self.velocity_pub = self.create_publisher(Twist, "/cmd_vel", 1)

    def control(self, m):
        self.base = json.loads(m.data)
        self.base_time = now()

    def tracking(self, m):
        self.tracking_mode = m.data
        self.track_time = now()
        if m.data != "VIO":
            self.since = 0

    def loc(self, m):
        generation = m.data.partition("generation=")[2].split(" ")[0]
        state = m.data.partition(":")[0].strip()
        if (
            state != "LOCALIZED"
            or self.generation != generation
            or now() - self.loc_time > 1.2
        ):
            self.since = 0
        self.loc_state = state
        self.generation = generation
        self.loc_time = now()
        if not self.since and state == "LOCALIZED" and self.tracking_mode == "VIO":
            self.since = now()

    def odom(self, m):
        if m.header.frame_id != "map" or m.child_frame_id != "base_link":
            return
        p = position(m)
        if not all(map(math.isfinite, p)):
            return
        if self.pos and (
            now() - self.pose_time > 0.55 or math.dist(p[:2], self.pos[:2]) > 0.6
        ):
            self.since = 0
        self.pos = p
        self.pose_time = now()

    def vio(self, m):
        if self.mode != "mapping":
            return
        p = position(m)
        if not all(map(math.isfinite, p)):
            return
        self.vio_frames += 1
        if not self.trail:
            self.trail.append(p)
        d = math.dist(self.trail[-1][:2], p[:2])
        if 0.08 < d < 1.0:
            self.distance += d
            self.trail.append(p)
            self.trail = self.trail[-1000:]
        elif d >= 1.0:
            self.trail.clear()

    def cloud(self, m):
        if (
            self.mode != "mapping"
            or not m.width
            or m.is_bigendian
            or m.point_step != 16
        ):
            return
        xyz = np.frombuffer(m.data, dtype="<f4").reshape(-1, 4)[:, :3]
        if not len(xyz):
            return
        try:
            self.surface = image(xyz)
            self.surface_id += 1
        except ValueError:
            pass

    def path(self, m):
        if m.header.frame_id == "map":
            self.route = [
                [p.pose.position.x, p.pose.position.y]
                for p in m.poses[:: max(1, len(m.poses) // 500)]
            ]

    def result(self, m):
        with self.lock:
            self.report = json.loads(m.data)

    def planner_pose(self, msg):
        # The SDK cancels by replacing the active goal with the current odom pose.
        # Only use a new sample after the velocity lease has been revoked.
        with self.lock:
            if (
                self.clear_since is None
                or self.clear_stamp
                or self.armed
                or self.mode != "nav"
                or not 0.35 <= now() - self.clear_since < 5
                or self.report.get("request_id") != self.expected
                or self.report.get("state") not in ("planning", "global")
                or msg.header.frame_id != "odom"
                or self.count_publishers("/planning/body_odom") != 1
                or self.count_publishers("/go2/web_nav/goal") != 1
                or self.goal_pub.get_subscription_count() != 1
            ):
                return
            stamp = self.get_clock().now()
            sample = msg.header.stamp
            age = stamp.nanoseconds - (sample.sec * 10**9 + sample.nanosec)
            point = msg.pose.pose.position
            if not 0 <= age < 550_000_000 or not all(
                math.isfinite(v) for v in (point.x, point.y, point.z)
            ):
                return
            cancel = PoseStamped()
            cancel.header.frame_id = "odom"
            cancel.header.stamp = stamp.to_msg()
            cancel.pose.position = point
            cancel.pose.orientation.w = 1.0
            self.clear_stamp = stamp.nanoseconds
            self.goal_pub.publish(cancel)

    def planner_path(self, msg):
        with self.lock:
            stamp = msg.header.stamp
            if self.clear_stamp and stamp.sec * 10**9 + stamp.nanosec >= self.clear_stamp:
                self.empty_path = msg.header.frame_id == "map" and not msg.poses

    def clear_timed_out(self):
        with self.lock:
            return self.clear_since is not None and now() - self.clear_since >= 5

    def check_clear(self):
        # Status and the retained SCAN input can arrive in either order. A goal
        # in the same cell normally ends as "failed" with an empty path.
        seq = self.report.get("request_id")
        if self.report.get("state") not in ("completed", "failed"):
            return
        if self.clear_stamp:
            if seq != self.expected + 1 or not self.empty_path:
                return
        elif seq != self.expected:
            return
        self.clear_since = None
        self.clear_stamp = 0
        self.cleared_id = seq
        self.route = []
        self.reason = ""

    def localized(self):
        return (
            self.loc_state == "LOCALIZED"
            and self.tracking_mode == "VIO"
            and self.since
            and now() - self.since >= 3
            and now() - self.pose_time < 0.55
            and now() - self.loc_time < 1.2
            and now() - self.track_time < 1.2
        )

    def enabled(self):
        b = self.base
        return (
            self.mode == "nav"
            and now() - self.base_time < 0.5
            and b.get("robot") == cfg["robot"]
            and b.get("navigation_enabled")
            and not b.get("ai_agent_enabled")
            and b.get("control_source") == "web"
            and b.get("mode") == "walk"
            and not b.get("protective_crouch")
            and not b.get("calibration_active")
            and b.get("imu_valid")
            and not b.get("startup_pose_invalid")
            and self.localized()
        )

    def disarm(self, reason, *, clear=False):
        with self.lock:
            if self.armed:
                self.armed = False
                self.goal_id = ""
                self.reason = reason
                self.velocity_pub.publish(Twist())
                self.get_logger().info(
                    f"独立导航停止 request_id={self.expected} 原因={reason}"
                )
                if clear and self.mode == "nav":
                    self.clear_since = now()
                    self.empty_path = False
            if not clear:
                self.clear_since = None
                self.clear_stamp = 0

    def cancel_goal(self, goal_id):
        # After reconnect the console can cancel the task it sees. A delayed
        # request must never cancel a subsequent task, even after a restart.
        with self.lock:
            require(
                self.armed and goal_id and goal_id == self.goal_id,
                "任务已变化，请刷新状态",
            )
            self.disarm("已取消", clear=True)

    def check(self):
        if not self.enabled() or self.generation != self.lock_generation:
            return "定位或控制权变化"
        if now() - self.command_at > 180:
            return "单次任务超时"
        if (
            self.count_publishers("/go2/web_nav/goal") != 1
            or self.count_publishers("/cmd_vel") != 1
        ):
            return "检测到其他控制源"
        seq = self.report.get("request_id", -1)
        if seq == self.expected - 1 and now() - self.command_at < 2:
            return ""
        if seq != self.expected:
            return "路线编号变化"
        if self.report.get("state") not in ("planning", "global"):
            return "路线已结束"
        return ""

    def watchdog(self):
        with self.lock:
            if self.clear_since is not None and not self.clear_timed_out():
                self.check_clear()
            if self.armed:
                why = self.check()
                if why:
                    self.disarm(why, clear=why != "路线已结束")

    def velocity(self, m):
        with self.lock:
            if not self.armed:
                return
            why = self.check()
            if why:
                self.disarm(why, clear=why != "路线已结束")
                return
            if (
                self.report.get("request_id") != self.expected
                or self.report.get("state") != "global"
            ):
                return
            t = self.vel_stamp
            if t <= self.sent_ns or not 0 <= time.time_ns() - t < 200000000:
                return
            if self.count_publishers("/go2/web_nav/velocity") != 1:
                return
            velocity = (m.linear.x, m.linear.y, m.angular.z)
            if not all(math.isfinite(v) for v in velocity):
                self.disarm("无效速度", clear=True)
                return
            out = Twist()
            out.linear.x, out.linear.y, out.angular.z = velocity
            self.velocity_pub.publish(out)

    def send(self, data):
        with self.lock:
            require(self.clear_since is None, "正在清除旧路线，请稍候")
            require(
                not self.armed
                and self.enabled()
                and data.get("generation") == self.generation,
                "需稳定定位且已交接导航档",
            )
            require(
                self.count_publishers("/go2/web_nav/goal") == 1
                and self.count_publishers("/cmd_vel") == 1
                and self.goal_pub.get_subscription_count() == 1
                and self.count_publishers("/go2/web_nav/velocity") == 1,
                "导航通道未独占",
            )
            require(
                self.report.get("state") in ("idle", "completed", "failed"),
                "上一条路径还未清除，请停止后重新启动独立导航",
            )
            target = PoseStamped()
            target.header.frame_id = "map"
            x, y, yaw = data["goal"]
            require(
                all(
                    type(n) in (float, int) and math.isfinite(n) and abs(n) < 10000
                    for n in (x, y, yaw)
                ),
                "目标无效",
            )
            target.pose.position.x = float(x)
            target.pose.position.y = float(y)
            target.pose.orientation.z = math.sin(yaw / 2)
            target.pose.orientation.w = math.cos(yaw / 2)
            target.header.stamp = self.get_clock().now().to_msg()
            self.cleared_id = None
            self.expected = int(self.report["request_id"]) + 1
            self.command_at = now()
            self.sent_ns = time.time_ns()
            self.lock_generation = self.generation
            self.reason = ""
            self.route = []
            self.goal_id = secrets.token_urlsafe(16)
            self.goal_pub.publish(target)
            self.armed = True

    def frame(self):
        require(
            self.mode in ("nav", "both", "mapping") and self.snap.service_is_ready(),
            "相机未就绪",
        )
        with self.frame_lock:
            if now() - self.last_frame < 0.17:
                return self.jpeg
            future = self.snap.call_async(Trigger.Request())
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(1.1):
                future.cancel()
                raise ValueError("相机超时")
            r = future.result()
            require(r.success, "暂时没有图像")
            self.jpeg = base64.b64decode(
                json.loads(r.message)["frames"][0]["data_base64"], validate=True
            )
            self.last_frame = now()
            return self.jpeg


class StampedExecutor(rclpy.executors.SingleThreadedExecutor):
    """Humble otherwise discards the DDS source timestamp before callback dispatch."""

    def _take_subscription(self, sub):
        if sub is not bridge.vel_sub:
            return super()._take_subscription(sub)
        with sub.handle:
            pair = sub.handle.take_message(sub.msg_type, sub.raw)
            if pair is not None:
                bridge.vel_stamp = pair[1].get("source_timestamp", 0)
                return pair[0]


def launch(label, cmd):
    filename = Path(os.environ["ROS_LOG_DIR"]) / (label + ".log")
    if filename.exists():
        filename.replace(filename.with_suffix(".previous.log"))
    with filename.open("wb") as f:
        return sp.Popen(
            cmd, stdin=sp.DEVNULL, stdout=f, stderr=sp.STDOUT, start_new_session=True
        )


def stop_child(proc):
    if not proc:
        return
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=150)
        except sp.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=15)


AGENT_MODES = ("agent", "both")


def agent_service():
    """Read the target and its required processes together, including CLI/boot starts."""
    target = "go2-agent.target"
    required = {"go2-agent-" + name + ".service" for name in ("body", "core", "voice", "judge")}
    try:
        result = sp.run(
            ["systemctl", "show", "-p", "Id", "-p", "Wants", "-p", "ActiveState", target, "go2-agent-*.service"],
            capture_output=True, text=True, timeout=4, check=True,
        )
        units = {}
        for block in result.stdout.strip().split("\n\n"):
            fields = dict(line.split("=", 1) for line in block.splitlines())
            units[fields["Id"]] = fields
        state = units[target]["ActiveState"]
    except (OSError, sp.SubprocessError, KeyError, ValueError):
        return "unknown"
    # Optional ASR and planner units depend on the selected Agent configuration.
    required.update(u for u in units[target].get("Wants", "").split() if u.startswith("go2-agent-"))
    if state == "active" and any(units.get(u, {}).get("ActiveState") != "active" for u in required):
        return "degraded"
    if state in ("inactive", "failed") and any(
        u.get("ActiveState") not in ("inactive", "failed") for u in units.values()
    ):
        return "transition"
    return state



def places_path(nav):
    return Path(nav.get("places_file") or Path(body["state_dir"]) / "places.json")


def save_config(path, obj, owner=None, mode=0o600, *, create=False):
    """Publish only complete files. Never replace a table another process just created."""
    fd, temp = tempfile.mkstemp(dir=path.parent, prefix=".go2-map-")
    try:
        with os.fdopen(fd, "w") as out:
            json.dump(obj, out, ensure_ascii=False, indent=2)
            out.write("\n")
            out.flush()
            if owner:
                os.fchown(out.fileno(), owner.st_uid, owner.st_gid)
            os.fchmod(out.fileno(), mode)
            os.fsync(out.fileno())
        if create:
            os.link(temp, path)
        else:
            os.replace(temp, path)
    finally:
        Path(temp).unlink(missing_ok=True)


def bindings():
    # Keep legacy/custom paths in a root-owned file, never in map metadata.
    path = BODY_FILE.with_name("web-places.json")
    try:
        index = json.loads(path.read_text())
    except FileNotFoundError:
        return {}
    require(isinstance(index, dict) and all(isinstance(v, dict) for v in index.values()), "地图关联文件损坏")
    return index


def read_places(path, map_id):
    require(path.is_file() and not path.is_symlink(), "地点表无法读取")
    table = json.loads(path.read_text())
    require(isinstance(table, dict) and table.get("map") == map_id, "地点表与地图不符，已保留原文件")
    points = table.get("places")
    require(isinstance(points, list), "地点表格式错误")
    for p in points:
        require(
            isinstance(p, dict) and isinstance(p.get("name"), str) and p["name"]
            and all(math.isfinite(float(p[k])) for k in ("x", "y", "yaw")),
            "地点格式错误",
        )
    return points


def check_map_identity(key, map_id, sites, index=None):
    # Imported maps can have the same manifest source in different directories.
    matches = {m["key"] for m in sites if m["ready"] and m["map_id"] == map_id}
    require(key in matches, "地图不可用，请重新选用")
    require(len(matches) == 1, "地图标识重复，请为不同地图配置唯一标识")
    if index is not None:
        require(index.get(map_id, {}).get("key", key) == key, "该地图标识已关联其他目录，请核对地图")


def bind_places(key, map_id):
    """Switch a stopped PCT body. body.json is the commit point for both consumers."""
    require(isinstance(map_id, str) and map_id.strip() and map_id != "REPLACE_WITH_MAP", "地图标识无效")
    nav = body.get("navigation", {})
    if nav.get("backend") != "pct":
        return "仅独立导航，Agent 未配置 PCT"
    require(not BODY_FILE.is_symlink() and json.loads(BODY_FILE.read_text()) == body,
            "Agent 配置已变化，请重新加载网页管理服务")
    index = bindings()
    check_map_identity(key, map_id, maps.list(), index)
    previous = nav.get("map")
    if previous and previous != "REPLACE_WITH_MAP":
        index.setdefault(previous, {})["file"] = str(places_path(nav))
    root = Path(body["state_dir"])
    # Map IDs can originate in imported metadata. Do not use them as path components.
    path = root / ("places-" + hashlib.sha256(map_id.encode()).hexdigest() + ".json")
    saved = index.get(map_id, {}).get("file")
    legacy_path = root / "places.json"
    warning = ""
    if saved:
        path = Path(saved)
    elif legacy_path.is_file() and not legacy_path.is_symlink():
        # An unbound legacy table is only a migration candidate. Bound files
        # and matching legacy tables still go through strict validation below.
        try:
            legacy = json.loads(legacy_path.read_text())
        except (OSError, ValueError):
            warning = " · 旧地点表无法读取，已保留原文件"
        else:
            if isinstance(legacy, dict) and legacy.get("map") == map_id:
                path = legacy_path
    require(path.is_absolute() and not path.is_symlink(), "地点表路径无效")
    if not path.exists():
        require(path.parent == root and root.is_dir(), "地点表目录不存在，请检查 Agent 配置")
        save_config(path, {"map": map_id, "places": []}, root.stat(), create=True)
    points = read_places(path, map_id)
    index[map_id] = {"key": key, "file": str(path)}
    updated = {**nav, "map": map_id}
    if path == legacy_path:
        updated.pop("places_file", None)
    else:
        updated["places_file"] = str(path)
    require(agent_service() in ("inactive", "failed"), "请先停止 Agent 再切换地图")
    save_config(BODY_FILE.with_name("web-places.json"), index)
    if nav != updated:
        owner = BODY_FILE.stat()
        save_config(BODY_FILE, {**body, "navigation": updated}, owner, stat.S_IMODE(owner.st_mode))
        body["navigation"] = updated
    summary = f"{len(points)} 个地点" if points else "暂无地点，定位后可标记"
    return "已关联 Agent · " + summary + warning


def check_live_map(map_id):
    live = operator("place.list")
    require(
        live.get("map") == map_id and not live.get("problem")
        and live.get("file") == str(places_path(body["navigation"])),
        "Agent 当前地点表不匹配，请停服后在第 7 页重新选用地图",
    )


class Services:
    def __init__(self):
        self.camera = None
        self.snapshot = None
        self.job = threading.Lock()
        self.result = "请选择服务"
        self.agent = {}
        self.agent_service = "unknown"
        self.visual_boot = None
        self.site = self.preview_key = self.picture = None
        self.scan = None
        self.recorded_at = 0
        self.record_name = ""
        self.record_bytes = 0
        self.record_change = 0
        self.worker = None
        self.mode = "off"
        self.done = False
        self.active_sites = maps.list()
        for item in self.active_sites:
            if item.get("recording") and item["status"] in ("正在建图", "正在录制"):
                meta = maps.session(item["key"])
                item["status"] = meta["status"] = (
                    "任务中断，请从录像重试" if item["retry"] else "录制中断"
                )
                write_json(maps.sessions / item["key"] / "web.json", meta)
        # Never silently select another site when the configured map is missing.
        default = cfg.get("default")
        nav = body.get("navigation", {})
        try:
            index = bindings() if nav.get("backend") == "pct" else {}
            saved = index.get(nav.get("map"), {})
        except (OSError, ValueError) as exc:
            self.result = "读取地图关联失败，请检查 web-places.json"
            print(self.result, exc, flush=True)
            return
        default = saved.get("key", default)
        selected = next((m for m in self.active_sites if m["key"] == default and m["ready"]), None)
        if "key" in saved or (selected and nav.get("backend") == "pct" and selected["map_id"] == nav.get("map")):
            try:
                check_map_identity(default, nav["map"], self.active_sites, index)
            except ValueError as exc:
                self.result = "上次选用的地图不可用 · " + str(exc)
                return
        if selected:
            try:
                self.picture = load_cloud(default)
            except (OSError, ValueError, OverflowError, IndexError, cv2.error) as exc:
                self.result = "默认点云加载失败，请检查地图"
                print(self.result, exc, flush=True)
            else:
                self.site = self.preview_key = default

    def sync_agent(self):
        """Called at startup and under the job lock. Discovery never starts or stops an Agent."""
        if self.mode not in ("off", *AGENT_MODES):
            return
        service = agent_service()
        agent = self.read_agent() if service in ("active", "degraded") else {}
        self.agent_service = "degraded" if service == "active" and not agent else service
        self.agent = agent
        if self.mode == "both" and agent and agent["boot"] != self.visual_boot:
            self.stop_visual()
            bridge.select("agent")
            self.mode = "agent"
            self.result = "Agent 已重启，请重新开启导航"
        if service in ("inactive", "failed"):
            if self.mode in AGENT_MODES:
                self.stop_visual()
                bridge.select("off")
                self.mode = "off"
                self.result = "Agent 已停止"
        elif self.mode == "off" and service in ("active", "degraded"):
            bridge.select("agent")
            self.mode = "agent"
            self.result = "普通 Agent 正在运行"

    def current_agent(self, boot):
        agent = self.read_agent()
        require(boot and agent.get("boot") == boot, "Agent 已变化或未就绪，请刷新后重试")
        return agent

    def check_switch(self, boot):
        guard("agent")
        agent = self.current_agent(boot)
        require(
            self.agent_service == "active" and agent["ready"] and agent["stopped"]
            and agent["active_actions"] == [] and not bridge.armed
            and (self.mode != "both" or bridge.report.get("state") in ("idle", "completed", "failed")),
            "请等待 Agent 就绪、动作和导航结束并停稳",
        )

    def recording(self):
        scan = self.scan
        if not scan:
            return None
        try:
            size = (scan / "capture/camera0.mkv").stat().st_size
        except FileNotFoundError:
            size = 0
        return {
            "name": self.record_name,
            "elapsed": int(now() - self.recorded_at),
            "size": size,
            "free": shutil.disk_usage(scan).free,
        }

    def report(self):
        with bridge.lock:
            goal_id = bridge.goal_id if bridge.armed else ""
        task = bridge.build_task
        picture = self.picture
        surface = bridge.surface
        if self.mode == "mapping":
            picture = surface
        tracked = now() - bridge.track_time < 1.5
        pos = (
            bridge.pos
            if now() - bridge.pose_time < 0.55 and bridge.loc_state == "LOCALIZED"
            else None
        )
        return {
            "mode": self.mode,
            "recording": self.recording(),
            "building": task.state() if task else None,
            "busy": self.job.locked(),
            "message": self.result,
            "agent": self.agent,
            "agent_service": self.agent_service,
            "site": self.site,
            "preview": self.preview_key,
            "sites": self.active_sites,
            "picture": picture[1] if picture else None,
            "revision": bridge.surface_id,
            "base": bridge.base.get("mode", ""),
            "generation": bridge.generation,
            "stable": bool(bridge.localized()),
            "position": pos,
            "tracking": bridge.tracking_mode if tracked else "等待图像",
            "localization": bridge.loc_state
            if now() - bridge.loc_time < 1.2
            else "未定位",
            "route": bridge.route if self.mode in ("nav", "both") else [],
            "progress": bridge.report.get("state", ""),
            "cleared": bridge.cleared_id is not None
            and bridge.report.get("request_id") == bridge.cleared_id,
            "clearing": bridge.clear_since is not None,
            "armed": bool(goal_id),
            "goal_id": goal_id,
            "reason": bridge.reason,
            "trail": (bridge.trail[:-1:4] + bridge.trail[-1:])
            if self.mode == "mapping"
            else [],
            "distance": round(bridge.distance, 1),
            "frames": bridge.vio_frames,
            "navigation": bridge.base.get("navigation_enabled", False),
            "ai": bridge.base.get("ai_agent_enabled", False),
            "places": self.places(),
            "new_map": self.scan.name if self.scan else None,
        }

    def places(self):
        if not self.site or self.preview_key != self.site or self.mode == "mapping":
            return []
        try:
            nav = body.get("navigation", {})
            if nav.get("backend") == "pct":
                check_map_identity(self.site, nav["map"], self.active_sites)
                return [
                    {"name": p["name"], **{k: float(p[k]) for k in ("x", "y", "yaw")}}
                    for p in read_places(places_path(nav), nav["map"])
                ]
        except (OSError, KeyError, ValueError, TypeError, OverflowError):
            pass
        return []

    def read_agent(self):
        if not Path(body["operator_socket"]).exists():
            return {}
        try:
            st = operator("status")
            if not st.get("boot") or st.get("robot_id") != body["robot_id"]:
                return {}
            return {
                k: st.get(k)
                for k in (
                    "boot",
                    "owned",
                    "ready",
                    "motion_ready",
                    "stopped",
                    "posture",
                    "latch",
                    "issues",
                    "blockers",
                    "active_actions",
                )
            }
        except (OSError, ValueError):
            return {}

    def agent_cmd(self, cmd):
        env = {
            k: v
            for k, v in os.environ.items()
            if k in ("HOME", "PATH", "LANG", "LC_ALL")
        }
        with (Path(os.environ["ROS_LOG_DIR"]) / "agent.log").open("ab") as out:
            proc = sp.run(
                [sdk / "bin/go2-agent", cmd],
                env=env,
                timeout=220,
                check=False,
                stdout=out,
                stderr=sp.STDOUT,
            )
        require(proc.returncode == 0, "Agent 操作失败，请查看 agent.log")

    def start(self, mode, name):
        reuse = self.mode in AGENT_MODES and mode in AGENT_MODES and self.mode != mode
        require(self.mode == "off" or reuse, "请先结束当前服务")
        boot = self.agent.get("boot")
        if reuse and mode == "agent":
            self.check_switch(boot)
            self.result = "正在关闭导航，保留普通 Agent"
            self.stop_visual()
            bridge.select("agent")
            self.mode = "agent"
            return "已切回普通 Agent"
        d = guard(mode)
        require(
            not active("spacemit-vslam-navigation.service"),
            "手动导航运行中，请先通过原入口停止",
        )
        if not reuse:
            require(self.agent_service in ("inactive", "failed"), "请等待 Agent 状态稳定")
        if mode in ("nav", "both"):
            require(self.site, "请先在第 7 页选用可导航的地图")
            args = maps.navigation(self.site, mode == "both")
            if mode == "both":
                map_id = maps.inspect(self.site)["map_id"]
                nav = body.get("navigation", {})
                require(nav.get("backend") == "pct", "Agent 未配置 PCT 地图导航")
                require(map_id == nav.get("map"), "请先停服，在第 7 页选用地图以关联 Agent")
                check_map_identity(self.site, map_id, maps.list(), bindings())
        if mode != "agent":
            device = json.loads(maps.camera.read_text())["camera"]["device"]
            require(Path(device).is_char_device(), "未检测到双目相机，请确认 USB 连接")
            require(
                not d["camera"]["enabled"]
                and sp.run(["fuser", "-s", device], check=False).returncode == 1,
                "请关闭相机预览和跟随，确认双目相机已连接",
            )
        if mode == "mapping":
            self.scan, args = maps.begin(name)
            self.recorded_at = self.record_change = now()
            self.record_bytes = 0
            self.record_name = name.strip()
        elif mode in ("nav", "both"):
            self.picture = load_cloud(self.site)
            self.preview_key = self.site
            if not reuse:
                guard(mode)
        started = None
        try:
            if not reuse and mode in AGENT_MODES:
                self.result = "Agent 正在加载模型，约需 1 分钟，请保持停稳"
                self.agent_cmd("start")
                self.sync_agent()
                started = boot = self.agent.get("boot")
                require(
                    boot and self.agent_service == "active" and self.agent["stopped"],
                    "Agent 未就绪或未停稳，请核对状态",
                )
                guard(mode)
            if mode == "both":
                check_live_map(map_id)
                self.check_switch(boot)
            bridge.select(mode)
            self.mode = mode
            if mode != "agent":
                self.result = "双目相机预热中"
                self.camera = launch(mode, args)
                deadline = now() + 55
                while now() < deadline:
                    require(self.camera.poll() is None, "视觉进程退出，请查看对应日志")
                    if mode == "mapping" and not self.recording()["size"]:
                        time.sleep(0.35)
                        continue
                    if (
                        bridge.track_time
                        and now() - bridge.track_time < 2
                        and bridge.tracking_mode not in ("WAIT", "STOPPED", "ERROR")
                    ) and (mode == "mapping" or bridge.report.get("state") == "idle"):
                        break
                    time.sleep(0.35)
                else:
                    raise ValueError("等待定位链路或规划器超时")
                self.snapshot = launch(
                    "snapshot",
                    [
                        "taskset",
                        "-c",
                        "6,7",
                        str(sdk / "lib/unitree_go2/left_snapshot"),
                    ],
                )
                for _ in range(30):
                    if bridge.snap.service_is_ready():
                        break
                    time.sleep(0.2)
                require(
                    self.snapshot.poll() is None and bridge.snap.service_is_ready(),
                    "快照服务未就绪",
                )
            if mode == "both":
                self.current_agent(boot)
                self.visual_boot = boot
            return {
                "mapping": "正在录制，等待 VIO 稳定后平地遥控",
                "agent": "普通 Agent 正在运行",
                "both": "Agent 和导航已启动，请等待定位",
                "nav": "独立导航已启动，请核对定位",
            }[mode]
        except Exception:
            if mode not in AGENT_MODES:
                self.shutdown(True)
            else:
                # Only roll back a session started by this request, never a reused or replaced one.
                self.stop_visual()
                if self.mode == "both":
                    bridge.select("agent")
                    self.mode = "agent"
                if started:
                    current = self.current_agent(started)
                    if current["stopped"] and current["active_actions"] == []:
                        self.agent_cmd("stop")
                        self.sync_agent()
            raise

    def stop_visual(self):
        self.visual_boot = None
        stop_child(self.snapshot)
        self.snapshot = None
        stop_child(self.camera)
        self.camera = None

    def shutdown(self, cancelled):
        bridge.disarm("已停止")
        self.result = (
            "正在保存录像并释放相机"
            if self.scan and not cancelled
            else "正在停止服务并释放资源"
        ) + (
            "，最多约 2 分钟"
            if self.scan
            else "，可能需要约 50 秒"
            if self.camera
            else ""
        )
        self.stop_visual()
        if self.scan:
            scan, self.scan = self.scan, None
            bridge.select("off")
            self.mode = "off"
            spec = maps.session(scan.name)
            spec["status"] = "录制结束，待建图"
            if not (scan / "capture/camera0.mkv").is_file():
                spec["status"] = "未录到画面，请检查相机"
            write_json(scan / "web.json", spec)
            if not cancelled:
                return self.build(scan)
            return spec["status"]
        bridge.select("off")
        self.mode = "off"
        return "服务已停止"

    def build(self, scan):
        require(self.mode == "off" and not bridge.build_task, "已有任务运行中")
        require(
            not active("go2-agent.target")
            and not active("spacemit-vslam-navigation.service"),
            "请先停止手动启动的 Agent 和导航",
        )
        task = OfflineMap(maps, scan)
        task.meta["status"] = "正在建图"
        write_json(scan / "web.json", task.meta)
        bridge.select("building")
        bridge.build_task = task
        self.mode = "building"
        self.worker = threading.Thread(target=task.run, daemon=True)
        self.worker.start()
        return "后台建图中，可离开页面"

    def action(self, action, data):
        if action in ("agent", "both", "nav", "mapping", "stop", "unlock", "mark", "remove"):
            self.sync_agent()
            if self.mode in AGENT_MODES or data.get("agent_boot"):
                require(
                    data.get("agent_boot") and data["agent_boot"] == self.agent.get("boot")
                    and data.get("from_mode") == self.mode,
                    "Agent 服务已变化，请核对当前状态后重试",
                )
        if self.mode == "building":
            require(action == "abort", "建图中，请等待完成或先取消建图")
            require(not bridge.build_task.ready, "地图已生成，请等程序释放资源")
            bridge.build_task.cancel.set()
            return "取消中，请等待后台进程退出"
        if action == "retry":
            require(self.mode == "off", "请先结束当前服务")
            guard()
            maps.session(data["key"])
            return self.build(maps.sessions / data["key"])
        if action in ("nav", "both"):
            require(data.get("site") == self.site, "已选地图发生变化，请核对后重试")
        if action in ("mapping", "agent", "nav", "both"):
            return self.start(action, data.get("name", ""))
        if action in ("stop", "save", "abort"):
            require(
                (action == "stop") == (self.mode != "mapping"),
                "请使用对应模式的结束按钮",
            )
            guard()
            if self.mode in AGENT_MODES:
                a = self.current_agent(data["agent_boot"])
                require(
                    a["stopped"] and a["owned"] is False and a["active_actions"] == [],
                    "Agent 还在控制，请先接管并停稳",
                )
                self.agent_cmd("stop")
                self.agent = {}
            return self.shutdown(action == "abort")
        if action == "unlock":
            require(
                self.mode in AGENT_MODES and self.agent_service == "active"
                and data.get("confirmed") is True,
                "需要现场确认",
            )
            # An explicit unlock may happen either before or after selecting AI.
            ai = bool(bridge.base.get("ai_agent_enabled"))
            guard("agent" if ai else None)
            a = self.current_agent(data["agent_boot"])
            require(
                a["ready"]
                and a["stopped"]
                and a["owned"] == ai
                and a.get("latch", {}).get("latched")
                and not a.get("issues")
                and a["active_actions"] == [],
                "检查停稳、故障和控制权",
            )
            operator("unlock")
            return "已请求解除锁存，请核对状态"
        if action in ("mark", "remove"):
            require(
                self.mode == "both" and bridge.localized(),
                "请启动 Agent + 导航并等待稳定定位",
            )
            guard()
            name = data.get("name", "")
            require(
                isinstance(name, str) and re.fullmatch(r"[\w .-]{1,32}", name.strip()),
                "地点名无效",
            )
            map_id = maps.inspect(self.site)["map_id"]
            check_map_identity(self.site, map_id, maps.list(), bindings())
            check_live_map(map_id)
            operator("place.add" if action == "mark" else "place.rm", name.strip())
            return "地点已更新"
        if action in ("select", "preview", "rename"):
            require(self.mode == "off", "请先停止服务")
            key = data["key"]
            site = maps.site(key)
            info = maps.inspect(key)
            if action == "rename":
                name = data.get("name")
                require(
                    isinstance(name, str)
                    and re.fullmatch(r"[\w .-]{1,32}", name.strip()),
                    "地图名无效",
                )
                path = site / "web.json"
                spec = json.loads(path.read_text()) if path.is_file() else {}
                spec["name"] = name.strip()
                write_json(path, spec)
                return "显示名称已更新"
            if action == "select":
                require(info["ready"], "尚未配齐规划图与坐标变换，不能切换")
                self.sync_agent()
                require(self.mode == "off" and self.agent_service in ("inactive", "failed"), "请先停止 Agent")
                require(not active("spacemit-vslam-navigation.service"), "请先停止手动导航")
                guard()
            if info["ready"]:
                picture = load_cloud(key)
            else:
                png = site / "surface-preview.png"
                require(png.exists(), "尚无可显示的点云快照")
                content = png.read_bytes()
                h, w = cv2.imdecode(
                    np.frombuffer(content, np.uint8), cv2.IMREAD_COLOR
                ).shape[:2]
                picture = (content, [0, 0, 1, w, h])
            if action == "select":
                guard()
                association = bind_places(key, info["map_id"])
                self.site = key
            self.picture = picture
            self.preview_key = key
            return (
                "已选择导航地图 · " + association if action == "select" else "仅预览 · " + info["status"]
            )
        raise ValueError("未知操作")

    def submit(self, name, data):
        require(self.job.acquire(False), "后台正在处理上一个请求")
        self.result = "正在处理，请稍候"

        def work():
            try:
                self.result = self.action(name, data)
            except (
                OSError,
                ValueError,
                TypeError,
                KeyError,
                RuntimeError,
                sp.SubprocessError,
                cv2.error,
            ) as e:
                self.result = "操作失败 · " + str(e)[:160]
                print("job", name, type(e).__name__, e, flush=True)
            finally:
                try:
                    self.active_sites = maps.list()
                    self.sync_agent()
                finally:
                    self.job.release()

        threading.Thread(target=work, daemon=True).start()

    def monitor(self):
        while not self.done:
            if self.job.acquire(False):
                try:
                    task = bridge.build_task
                    if task and task.done:
                        bridge.build_task = None
                        bridge.select("off")
                        self.mode = "off"
                        self.active_sites = maps.list()
                        self.result = task.error or (
                            "建图完成 · " + task.meta["name"] + "，请在地图管理中选用"
                        )
                    self.sync_agent()
                    exited = self.camera and self.camera.poll() is not None
                    rec = self.recording()
                    low = rec and rec["free"] < rec["size"] + int(2.5 * 1024**3)
                    if rec and rec["size"] != self.record_bytes:
                        self.record_bytes = rec["size"]
                        self.record_change = now()
                    stalled = rec and now() - self.record_change > 12
                    if rec and (exited or low or stalled):
                        self.shutdown(True)
                        self.active_sites = maps.list()
                        self.result = (
                            "录制中断 · "
                            + (
                                "磁盘空间不足"
                                if low
                                else "相机退出"
                                if exited
                                else "连续 12 秒未写入视频"
                            )
                            + "，请检查地图管理"
                        )
                    elif self.mode == "nav" and bridge.clear_timed_out():
                        # Never treat a lost acknowledgement as a successful cancel.
                        reason = bridge.reason
                        self.shutdown(False)
                        self.result = f"{reason}，路线清除确认失败，已关闭独立导航，请重新启动"
                    elif exited:
                        bridge.disarm("视觉进程退出")
                        self.result = "视觉服务异常退出，请停服检查日志"
                except (
                    OSError,
                    ValueError,
                    TypeError,
                    KeyError,
                    sp.SubprocessError,
                ) as e:
                    self.result = "监测失败 · " + str(e)[:120]
                finally:
                    self.job.release()
            time.sleep(1)


class Api(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def allowed(self):
        host = self.headers.get("Host", "")
        require(re.fullmatch(r"[a-zA-Z0-9.\-]+:8084", host), "地址错误")
        origin = "http://" + host[:-4] + "8082"
        require(self.headers.get("Origin", "") == origin, "仅接受本机控制台")
        return origin

    def reply(self, code, obj, mime="application/json"):
        payload = (
            obj
            if isinstance(obj, bytes)
            else json.dumps(obj, ensure_ascii=False, allow_nan=False).encode()
        )
        self.send_response(code)
        self.send_header("Access-Control-Allow-Origin", self.origin)
        self.send_header("Vary", "Origin")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Max-Age", "600")
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def handle_api(self):
        self.connection.settimeout(4)
        self.origin = self.allowed()
        if self.command == "OPTIONS":
            return self.reply(204, b"")
        if self.command == "GET":
            if self.path == "/status":
                return self.reply(200, svc.report())
            if self.path == "/frame":
                return self.reply(200, bridge.frame(), "image/jpeg")
            if self.path == "/cloud":
                photo = bridge.surface if svc.mode == "mapping" else svc.picture
                require(photo, "正在等待建图点云")
                return self.reply(200, photo[0], "image/png")
            raise ValueError("未知接口")
        require(
            self.path == "/action"
            and self.headers.get_content_type() == "application/json",
            "请求格式错误",
        )
        n = int(self.headers.get("Content-Length", 0))
        require(0 < n <= 2048, "请求长度无效")
        data = json.loads(self.rfile.read(n))
        name = data["action"]
        if name == "cancel":
            bridge.cancel_goal(data.get("goal_id"))
        elif name == "goal":
            # A cached client expects closing the page to stop the robot.
            require(data.get("onboard") is True, "请刷新网页并确认断网后继续导航")
            require(
                svc.mode == "nav"
                and not svc.job.locked()
                and data.get("site") == svc.site
                and data.get("confirmed") is True
                and still(robot()),
                "需独立导航、停稳并确认目标",
            )
            bridge.send(data)
        else:
            require(
                name
                in (
                    "agent",
                    "nav",
                    "both",
                    "mapping",
                    "save",
                    "retry",
                    "abort",
                    "stop",
                    "mark",
                    "remove",
                    "select",
                    "preview",
                    "rename",
                    "unlock",
                ),
                "操作无效",
            )
            svc.submit(name, data)
        self.reply(200, {"ok": True})

    def request_api(self):
        self.origin = "null"
        try:
            self.handle_api()
        except (ValueError, KeyError, TypeError, OSError) as e:
            try:
                self.reply(400, {"error": str(e)[:140]})
            except OSError:
                pass

    do_OPTIONS = do_POST = do_GET = request_api


if __name__ == "__main__":
    require(
        cfg["domain"] == int(os.environ["ROS_DOMAIN_ID"]) == body["ros_domain_id"]
        and cfg["robot"] == body["go2_robot"]
        and Path("/proc/device-tree/serial-number").read_bytes().strip(b"\x00").decode()
        == cfg["serial"],
        "配置与本机不符",
    )
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    bridge = Bridge()
    svc = Services()
    try:
        svc.sync_agent()
    except (OSError, ValueError) as exc:
        print("未恢复网页 Agent 状态", exc, flush=True)
    http = ThreadingHTTPServer(("", 8084), Api)
    executor = StampedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=http.serve_forever, daemon=True).start()
    threading.Thread(target=svc.monitor, daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: setattr(svc, "done", True))
    signal.signal(signal.SIGINT, lambda *_: setattr(svc, "done", True))
    try:
        while not svc.done:
            executor.spin_once(timeout_sec=0.25)
    finally:
        bridge.disarm("关闭服务")
        http.shutdown()
        svc.job.acquire(timeout=230)
        if bridge.build_task:
            bridge.build_task.cancel.set()
            svc.worker.join(timeout=35)
        stop_child(svc.snapshot)
        stop_child(svc.camera)
        bridge.destroy_node()
        rclpy.shutdown()
