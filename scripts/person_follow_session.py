#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Run the stereo camera, LAS2 and person tracking only while a Go2 client owns the preview."""

import json
import os
import runpy
import signal
import socket
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from unitree_go2.msg import FollowVelocity
import yaml

NAVIGATION_UNITS = ("spacemit-vslam-navigation.service", "navigation.service")
FOLLOW_TOPIC = "/go2/person_follow/"
STATUS_TIMEOUT = 0.6


def preview_camera(config, calibration, directory):
    """Use stereo camera accelerometer, gyro and exposure timestamps in the same clock domain."""
    try:
        left = yaml.safe_load(calibration.read_text())["cam0"]
        rotation = [float(v) for row in left["T_cam_imu"][:3] for v in row[:3]]
        shift = float(left["timeshift_cam_imu"]) * 1000
    except (yaml.YAMLError, TypeError, KeyError, ValueError) as error:
        raise RuntimeError("画面防抖需要左目与相机 IMU 的联合标定") from error
    if len(rotation) != 9 or not -100 < shift < 100:
        raise RuntimeError("双目 IMU 标定格式错误")
    # Avoid changing navigation's camera config or publishing duplicate AHRS data.
    config["imu"]["enabled"] = True
    config["imu"]["ahrs"] = {"enabled": False}
    imu = config["imu"]
    fps = int(config["camera"]["fps"])
    hz = float(imu.get("nominal_frequency_hz", 0) or imu.get("samples_per_frame", 0) * fps)
    if not 100 <= hz <= 4000 or not 1 <= fps <= 60:
        raise RuntimeError("画面防抖需要有效的相机和 IMU 采样率")
    params = ["-p", f"camera_from_imu:={rotation}", "-p", f"imu_shift_ms:={shift}", "-p", f"imu_hz:={hz}"]
    profile = os.getenv("GO2_FOLLOW_EIS_PROFILE")
    if profile:
        if profile == "edu1":
            profile = Path(get_package_share_directory("unitree_go2")) / "config/eis_edu1.yaml"
        profile_path = Path(profile)
        if not profile_path.is_file():
            raise RuntimeError(f"缺少防抖专用配置 {profile_path}")
        output = config["streams"]["left"]["output"]
        if (output["width"], output["height"], fps, hz) != (640, 400, 60, 600):
            raise RuntimeError("EDU1 防抖需要 640×400、60 FPS 左目和 600 Hz IMU")
        # Only the preview node consumes this file. LAS2 and camera_io keep the stereo calibration.
        params = ["--params-file", str(profile_path.resolve())]
    # Allow six frames of lookahead for the default profile plus two for capture and import.
    buffers = config.setdefault("buffers", {})
    buffers["max_exported_pairs"] = 8
    buffers["decoder_buffer_count"] = max(16, buffers.get("decoder_buffer_count", 0))
    config["calibration"]["file"] = str(calibration.resolve())
    path = Path(directory) / "camera.json"
    path.write_text(json.dumps(config))
    return path, [*params, "-r", f"/camera/imu/data_raw:={imu['raw']['ros_topic']}"]


def live_navigation_launch(proc=Path("/proc")):
    """Detect the SDK launch before its ROS publishers or camera are ready, even in another ROS domain."""
    for process in proc.iterdir():
        if not process.name.isdecimal():
            continue
        try:
            command = (process / "cmdline").read_bytes()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if b"navigation_launch.py" not in command:
            continue
        args = command.rstrip(b"\0").split(b"\0")
        # ros2 may run through a Python shebang. Match argv, never embedded shell text.
        if b"source:=replay" in args:
            continue
        if os.path.basename(args[0]) != b"ros2":
            args = args[1:]
        if len(args) < 3 or os.path.basename(args[0]) != b"ros2" or args[1] != b"launch":
            continue
        if args[2:4] == [b"bringup", b"navigation_launch.py"] or os.path.basename(args[2]) == b"navigation_launch.py":
            return True
    return False


def navigation_service_busy():
    result = subprocess.run(
        ["systemctl", "show", "--property=ActiveState", "--value", *NAVIGATION_UNITS],
        check=True, capture_output=True, text=True, timeout=1,
    )
    return any(state in ("active", "activating", "deactivating", "reloading") for state in result.stdout.split())


class PersonFollowSession(Node):
    def __init__(self):
        super().__init__("go2_person_follow_session")
        root = self.declare_parameter("navigation_root", "").value
        self.root = Path(root).expanduser()
        self.socket_dir = tempfile.TemporaryDirectory(prefix="go2-follow-")
        # The SDK gateway checks for a datagram endpoint even without the optional trajectory panel.
        self.touch_path = str(Path(self.socket_dir.name) / "preview.sock")
        self.touch = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.touch.bind(self.touch_path)
        self.models = Path(self.declare_parameter("model_dir", "").value)
        self.children = []
        self.start_ns = 0
        self.commands = self.create_publisher(FollowVelocity, FOLLOW_TOPIC + "cmd_vel", qos_profile_sensor_data)
        self.error_pub = self.create_publisher(String, FOLLOW_TOPIC + "error", 1)
        self.alive_pub = self.create_publisher(Bool, FOLLOW_TOPIC + "session_alive", 1)
        self.busy_pub = self.create_publisher(
            Bool, FOLLOW_TOPIC + "navigation_busy",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.navigation_busy = None
        self.active_at = 0.0
        self.preview_off_reason = "尚未收到运控状态"
        self.attempted = False
        self.wait_for_manual = True
        self.failed = False
        self.stop_deadline = 0.0
        self.next_navigation_check = 0.0
        self.status_sub = self.create_subscription(
            String, "/go2/status", self.on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.timer = self.create_timer(0.2, self.update)

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            enabled = data.get("person_follow_preview")
            self.start_ns = int(data.get("person_follow_start_ns", 0))
            now = time.monotonic()
            if self.active_at and now - self.active_at >= STATUS_TIMEOUT:
                self.status_timeout()
            self.active_at = now if enabled is True else 0.0
            if enabled is False:
                self.wait_for_manual = False
                self.failed = False
                self.preview_off_reason = (
                    f"运控关闭预览 mode={data.get('mode')} protective_crouch={data.get('protective_crouch')}"
                )
                self.attempted = False
            elif enabled is True and data.get("person_follow_enabled") is False:
                self.wait_for_manual = False
            elif enabled is not True:
                self.status_timeout()
                self.preview_off_reason = "运控状态缺少有效的预览标记"
        except (TypeError, ValueError, AttributeError):
            self.status_timeout()
            self.preview_off_reason = "运控状态解析失败"

    def status_timeout(self):
        # Do not replay a latched automatic command on reconnect. Wait until
        # the controller acknowledges that the old motion session has ended.
        self.active_at = 0.0
        self.attempted = False
        self.wait_for_manual = True
        self.alive_pub.publish(Bool(data=False))
        if self.children and not self.stop_deadline:
            self.error_pub.publish(String(data="运控状态中断，恢复后请重新确认跟随"))
            self.stop()

    def check_navigation(self, now, starting):
        # Poll the live launch while following. Avoid a systemctl process on every camera check.
        check_service = starting or now >= self.next_navigation_check
        if check_service:
            self.next_navigation_check = now + 1.0
        try:
            # A standalone VIO publisher does not own the navigation stack.
            busy = live_navigation_launch() or any(
                endpoint.node_name == "navigation_bridge"
                for endpoint in self.get_subscriptions_info_by_topic("/las2/depth_desc")
            )
            if not busy:
                busy = navigation_service_busy() if check_service else self.navigation_busy
        except (OSError, subprocess.SubprocessError) as error:
            busy = True
            self.get_logger().warning(f"无法确认导航状态，暂停双目跟随：{error}")
        if busy != self.navigation_busy:
            self.navigation_busy = busy
            self.busy_pub.publish(Bool(data=busy))
        return busy

    def start_pipeline(self):
        models = self.models
        detector = models / "yolov8n_352x640_no_dfl.q.onnx"
        tracker = models / "avtrack_deit_depth6.q.onnx"
        prefix = Path(get_package_prefix("unitree_go2"))
        depth = prefix / "models/vision/LAS2_M_288x384.fp16.onnx"
        if not depth.is_file():
            depth = Path.home() / ".cache/models/vision" / depth.name
        depth = Path(os.getenv("LAS2_MODEL_PATH", depth))
        app = prefix / "lib/unitree_go2/person_follow_node"
        camera = self.root / "camera.json"
        config = json.loads(camera.read_text())
        calibration = camera.parent / config["calibration"]["file"]
        camera_node = Path(get_package_prefix("camera_io")) / "lib/camera_io/camera_mpp_publisher"
        depth_node = Path(get_package_prefix("las2")) / "lib/las2/las2_node"
        video = Path(get_package_prefix("rtsp_preview"))
        encoder = video / "lib/rtsp_preview/rtsp_preview_node"
        gateway = video / "bin/rtsp-preview-webrtc-gateway"
        mount = Path(get_package_share_directory("navigation_bridge")) / "config/stereo_navigation.yaml"
        scripts = Path(get_package_share_directory("bringup")) / "scripts"
        geometry = runpy.run_path(str(scripts / "stereo_layout.py"))
        crops = geometry["las2_crop_parameters"](geometry["resolve_layout"](config))
        layout = [arg for key, value in crops.items() for arg in ("-p", f"{key}:={value}")]
        mpp = Path(get_package_prefix("camera_io")) / "lib/libspacemit_mpp.so.1"
        env = dict(os.environ, MPP_PLUGIN_DIR=str(mpp.parent))
        for path in (camera, calibration, detector, tracker, depth, app, camera_node, depth_node,
                     encoder, gateway, mount, mpp):
            if not path.is_file():
                raise RuntimeError(f"缺少跟随文件 {path}")
        device = Path(config["camera"]["device"])
        if not device.is_char_device():
            raise RuntimeError(f"双目设备不可用 {device}")
        full_topic = config["streams"]["full"]["topic"]
        left = config["streams"]["left"]
        if (left["output"]["width"], left["output"]["height"]) != (640, 400):
            raise RuntimeError("跟随需要 640×400 左目输出")
        fps = int(config["camera"]["fps"])
        if self.count_publishers(full_topic) or self.count_publishers("/las2/depth_desc"):
            raise RuntimeError("双目相机或深度话题已被占用，请先退出独立导航")

        def start(cpu, executable, preload, *args):
            command = [str(executable), "--ros-args", *args]
            if cpu is not None:
                command = ["taskset", "-c", cpu, *command]
            self.children.append(subprocess.Popen(
                ["setpriv", "--pdeathsig", "KILL", *command],
                env=dict(env, LD_PRELOAD=str(preload)), start_new_session=True))

        eis_args = []
        if os.getenv("GO2_FOLLOW_EIS") == "true":
            if not app.with_name("follow_eis_node").is_file():
                raise RuntimeError("未构建画面防抖节点 follow_eis_node")
            camera, eis_args = preview_camera(config, calibration, self.socket_dir.name)
        ready = "/las2/ready"
        start("4", depth_node, f"{mpp}:libonnxruntime.so.1:libspacemit_ep.so.2",
              "-p", f"input_topic:={full_topic}", "-p", f"calibration_file:={calibration}",
              "-p", f"model_path:={depth}", "-p", "pose_gate_topic:=''", "-p", "output_topic:=/las2/depth_desc",
              "-p", "core_count:=1", "-p", "threads_per_instance:=2", "-p", "core_affinity:=8;9",
              "-p", "queue_depth:=2", "-p", f"ready_topic:={ready}", *layout)
        start("2", camera_node, mpp, "-p", f"config_file:={camera}", "-p", "autostart:=true",
              "-p", f"autostart_ready_topic:={ready}", "-p", "autostart_ready_timeout_sec:=120.0",
              "-p", "autostart_shutdown_on_failure:=true")
        url = "rtsp://127.0.0.1:8556/left"
        video_topic = left["topic"]
        if eis_args:
            video_topic = FOLLOW_TOPIC + "preview_frame"
            start("0,1,5", app.with_name("follow_eis_node"), mpp, *eis_args,
                  "-p", f"left_crop_x:={left['crop']['x']}",
                  "-r", f"/camera/full/frame_desc:={full_topic}",
                  "-r", f"/camera/left/frame_desc:={left['topic']}",
                  "-r", f"/camera/left/camera_info:={left['camera_info_topic']}")
        start("2", encoder, mpp, "-p", f"input_topic:={video_topic}", "-p", f"fps:={fps}",
              "-p", f"gop:={fps}", "-p", f"rtsp_url:={url}", "-p", "autostart:=true")
        self.children.append(subprocess.Popen(
            ["setpriv", "--pdeathsig", "KILL", "taskset", "-c", "2", str(gateway), "-listen", "127.0.0.1:8896",
             "-rtsp", url, "-touch-socket", self.touch_path], env=env, start_new_session=True))
        start(None, app, mpp,
              "--params-file", str(mount), "-p", f"model_path:={detector}", "-p", f"tracker_model_path:={tracker}",
              "-r", f"/camera/left/frame_desc:={left['topic']}",
              "-r", f"/camera/left/camera_info:={left['camera_info_topic']}")

    def fail(self, reason):
        self.failed = True
        self.alive_pub.publish(Bool(data=False))
        self.get_logger().error(reason)
        self.error_pub.publish(String(data=reason))
        self.stop()

    def update(self):
        now = time.monotonic()
        if self.active_at and now - self.active_at >= STATUS_TIMEOUT:
            self.get_logger().warning("跟随画面已停止：/go2/status 超时")
            self.status_timeout()
            return
        healthy = not self.failed and not self.wait_for_manual
        self.alive_pub.publish(Bool(data=healthy))
        active = self.active_at > 0 and healthy
        starting = active and not self.children and not self.attempted
        if self.stop_deadline:
            if not any(self.group_exists(child) for child in self.children):
                self.children.clear()
                self.stop_deadline = 0
            elif now >= self.stop_deadline:
                for child in self.children:
                    self.signal_group(child, signal.SIGKILL)
            return
        if active or now >= self.next_navigation_check:
            if self.check_navigation(now, starting) and active:
                if self.children or starting:
                    self.attempted = True
                    self.fail("导航优先，双目跟随已停止。退出导航后请重新打开跟随画面")
                return
        if not active:
            stopping = bool(self.children)
            self.stop()
            if stopping:
                self.get_logger().info(f"跟随画面已停止：{self.preview_off_reason}")
            return
        if self.children:
            exited = next((child for child in self.children if child.poll() is not None), None)
            if exited is not None:
                args = exited.args[3:]  # Skip setpriv and its parent-death signal.
                program = args[3] if args[:2] == ["taskset", "-c"] else args[0]
                self.fail(f"跟随服务 {Path(program).name} 已退出，退出码 {exited.returncode}，请关闭画面后重试")
        elif not self.attempted:
            self.attempted = True
            try:
                self.start_pipeline()
                # Loading the ROS environment can exceed one timer period. Drain queued status first.
                self.timer.reset()
            except (OSError, RuntimeError, ValueError, TypeError, LookupError, subprocess.SubprocessError) as error:
                self.fail(f"跟随画面未启动：{error}")

    def stop(self):
        if self.children and not self.stop_deadline:
            self.stop_deadline = time.monotonic() + 5.0
            for child in reversed(self.children):
                self.signal_group(child, signal.SIGINT)
            if self.context.ok():
                stop = FollowVelocity(start_ns=self.start_ns)
                stop.header.stamp = self.get_clock().now().to_msg()
                self.commands.publish(stop)

    @staticmethod
    def signal_group(child, signum):
        try:
            os.killpg(child.pid, signum)
            return True
        except ProcessLookupError:
            return False

    def group_exists(self, child):
        child.poll()
        return self.signal_group(child, 0)

    def close(self):
        self.stop()
        self.touch.close()
        self.socket_dir.cleanup()
        for child in self.children:
            try:
                child.wait(timeout=max(0.05, self.stop_deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                self.signal_group(child, signal.SIGKILL)
                child.wait()
            self.signal_group(child, signal.SIGKILL)


def main():
    # The official service applies taskset before Python starts in its own scope.
    if not os.getenv("GO2_AFFINITY_PROFILE"):
        cpus = os.getenv("GO2_PERSON_FOLLOW_CPUS") or "0,1,5"
        os.sched_setaffinity(0, {int(cpu) for cpu in cpus.split(",")})
    rclpy.init()
    session = PersonFollowSession()
    try:
        rclpy.spin(session)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        session.close()
        session.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
