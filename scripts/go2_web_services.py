# SPDX-License-Identifier: Apache-2.0
"""Optional Go2 web navigation manager, independent of the control process."""

import base64
import json
import math
import os
import re
import secrets
import shutil
import signal
import socket
import subprocess as sp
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
body = json.loads(Path("/etc/unitree-go2-agent/body.json").read_text())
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
        self.lease = ""
        self.reason = ""
        self.loc_state = "等待定位"
        self.generation = ""
        self.tracking_mode = "等待图像"
        self.loc_time = self.track_time = self.pose_time = self.since = 0
        self.pos = None
        self.route = []
        self.report = {}
        self.trail = []
        self.surface = None
        self.surface_id = 0
        self.last_frame = 0
        self.distance = 0.0
        self.vel_stamp = 0
        self.command_at = 0
        self.client_at = 0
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
        self.report = json.loads(m.data)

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

    def disarm(self, reason):
        with self.lock:
            if self.armed:
                self.armed = False
                self.lease = ""
                self.reason = reason
                self.velocity_pub.publish(Twist())

    def update_goal(self, action, lease):
        # A delayed cancellation or heartbeat must never affect a newer goal.
        with self.lock:
            require(self.armed and lease and lease == self.lease, "任务已结束")
            if action == "cancel":
                self.disarm("已取消，请退出导航档并停服清空旧路线")
            else:
                self.client_at = now()

    def check(self):
        if not self.enabled() or self.generation != self.lock_generation:
            return "定位或控制权变化"
        if now() - self.client_at > 0.85:
            return "网页心跳中断"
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
            if self.armed:
                why = self.check()
                if why:
                    self.disarm(why)

    def velocity(self, m):
        with self.lock:
            if not self.armed:
                return
            why = self.check()
            if why:
                self.disarm(why)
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
            out = Twist()
            for obj, axis, v, limit in [
                (out.linear, "x", m.linear.x, 0.30),
                (out.linear, "y", m.linear.y, 0.18),
                (out.angular, "z", m.angular.z, 0.50),
            ]:
                if not math.isfinite(v):
                    self.disarm("无效速度")
                    return
                setattr(obj, axis, min(limit, max(-limit, v)))
            self.velocity_pub.publish(out)

    def send(self, data):
        with self.lock:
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
            self.expected = int(self.report["request_id"]) + 1
            self.client_at = self.command_at = now()
            self.sent_ns = time.time_ns()
            self.lock_generation = self.generation
            self.reason = ""
            self.route = []
            self.lease = secrets.token_urlsafe(16)
            self.goal_pub.publish(target)
            self.armed = True
            return self.lease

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


# Only reclaim a web-started systemd Agent after a web-only restart.
# A manually started Agent has a different body session.
AGENT_SESSION = Path("/run/go2-web-agent.boot")


class Services:
    def __init__(self):
        self.camera = None
        self.snapshot = None
        self.job = threading.Lock()
        self.result = "请选择服务"
        self.agent = {}
        self.agent_owned = False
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
        if any(m["key"] == default and m["ready"] for m in self.active_sites):
            try:
                self.picture = load_cloud(default)
            except (OSError, ValueError, OverflowError, IndexError, cv2.error) as exc:
                self.result = "默认点云加载失败，请检查地图"
                print(self.result, exc, flush=True)
            else:
                self.site = self.preview_key = default

    def resume_agent(self):
        if not AGENT_SESSION.is_file() or not active("go2-agent.target"):
            return
        expected = AGENT_SESSION.read_text().strip()
        if expected and operator("status").get("boot") == expected:
            self.agent_owned = True
            self.mode = "agent"
            bridge.select("agent")
            self.agent = self.read_agent()
            self.result = "普通 Agent 正在运行"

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
            "armed": bridge.armed,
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
            table = json.loads((Path(body["state_dir"]) / "places.json").read_text())
            if any(
                m["key"] == self.site and m["ready"] and m["map_id"] == table["map"]
                for m in self.active_sites
            ):
                return [
                    {k: p[k] for k in ("x", "y", "yaw", "name")}
                    for p in table["places"]
                ]
        except (OSError, KeyError, ValueError):
            pass
        return []

    def read_agent(self):
        if not Path(body["operator_socket"]).exists():
            return {}
        try:
            st = operator("status")
            return {
                k: st.get(k)
                for k in (
                    "owned",
                    "ready",
                    "motion_ready",
                    "stopped",
                    "posture",
                    "latch",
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
        require(self.mode == "off", "请先结束当前服务")
        d = guard(mode)
        require(
            not active("spacemit-vslam-navigation.service"),
            "手动导航运行中，请先通过原入口停止",
        )
        require(not active("go2-agent.target"), "手动 Agent 运行中，请先通过原入口停止")
        if mode in ("nav", "both"):
            require(self.site, "请先在第 7 页选用可导航的地图")
            args = maps.navigation(self.site, mode == "both")
            if mode == "both":
                require(
                    maps.inspect(self.site)["map_id"]
                    == body.get("navigation", {}).get("map"),
                    "请为当前地图配置 Agent 地点表",
                )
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
            guard(mode)
        try:
            if mode in ("agent", "both"):
                self.result = "Agent 正在加载模型，约需 1 分钟，请保持停稳"
                self.agent_owned = True
                self.agent_cmd("start")
                self.agent = self.read_agent() if self.agent_owned else {}
                require(self.agent and self.agent["stopped"], "Agent 未就绪或未停稳")
                guard(mode)
                boot = operator("status").get("boot")
                if boot:
                    AGENT_SESSION.write_text(boot)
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
            return {
                "mapping": "正在录制，等待 VIO 稳定后平地遥控",
                "agent": "普通 Agent 正在运行",
                "both": "Agent 和导航已启动，请等待定位",
                "nav": "独立导航已启动，请核对定位",
            }[mode]
        except Exception:
            self.shutdown(True)
            raise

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
        stop_child(self.snapshot)
        self.snapshot = None
        stop_child(self.camera)
        self.camera = None
        msg = "服务已停止"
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
        if self.agent_owned:
            self.agent_cmd("stop")
            AGENT_SESSION.unlink(missing_ok=True)
            self.agent_owned = False
        self.agent = {}
        self.mode = "off"
        return msg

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
        if action in ("mapping", "agent", "nav", "both"):
            return self.start(action, data.get("name", ""))
        if action in ("stop", "save", "abort"):
            require(
                (action == "stop") == (self.mode != "mapping"),
                "请使用对应模式的结束按钮",
            )
            guard()
            if self.agent_owned:
                a = operator("status")
                require(
                    a["stopped"] and not a["owned"] and not a["active_actions"],
                    "Agent 还在控制，请先接管并停稳",
                )
            return self.shutdown(action == "abort")
        if action == "unlock":
            require(
                self.agent_owned
                and self.mode in ("both", "agent")
                and data.get("confirmed") is True,
                "需要现场确认",
            )
            # An explicit unlock may happen either before or after selecting AI.
            ai = bool(bridge.base.get("ai_agent_enabled"))
            guard("agent" if ai else None)
            a = operator("status")
            require(
                a["ready"]
                and a["stopped"]
                and a["owned"] == ai
                and a.get("latch", {}).get("latched")
                and not a.get("issues")
                and not a["active_actions"],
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
            if info["ready"]:
                self.picture = load_cloud(key)
            else:
                png = site / "surface-preview.png"
                require(png.exists(), "尚无可显示的点云快照")
                content = png.read_bytes()
                h, w = cv2.imdecode(
                    np.frombuffer(content, np.uint8), cv2.IMREAD_COLOR
                ).shape[:2]
                self.picture = (content, [0, 0, 1, w, h])
            if action == "select":
                self.site = key
            self.preview_key = key
            return (
                "已选择导航地图" if action == "select" else "仅预览 · " + info["status"]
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
                    self.agent = self.read_agent() if self.agent_owned else {}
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
                    if self.agent_owned:
                        self.agent = self.read_agent()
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
        if name in ("cancel", "heartbeat"):
            bridge.update_goal(name, data.get("lease"))
        elif name == "goal":
            require(
                svc.mode == "nav"
                and not svc.job.locked()
                and data.get("site") == svc.site
                and data.get("confirmed") is True
                and still(robot()),
                "需独立导航、停稳并确认目标",
            )
            return self.reply(200, {"lease": bridge.send(data)})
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
        svc.resume_agent()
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
