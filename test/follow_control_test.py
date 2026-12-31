#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
#
# SPDX-License-Identifier: Apache-2.0
"""Exercise follow ownership with mock hardware and isolated ROS service names."""

import importlib.util
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from unittest.mock import Mock, patch

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32, String
from unitree_go2.msg import AgentFollow, FollowVelocity
from unitree_go2.srv import SetMode


def check_preview_profile(session):
    root = Path(__file__).resolve().parents[1]
    profile = root / "config/eis_edu1.yaml"
    camera = {
        "camera": {"fps": 60}, "streams": {"left": {"output": {"width": 640, "height": 400}}},
        "calibration": {}, "imu": {"samples_per_frame": 10, "raw": {"ros_topic": "/imu/raw"}},
    }
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, GO2_FOLLOW_EIS_PROFILE=""):
        calibration = Path(tmp) / "stereo.yaml"
        source = "cam0: {T_cam_imu: [[1,0,0],[0,1,0],[0,0,1]], timeshift_cam_imu: 0.002}"
        calibration.write_text(source)
        _, args = session.preview_camera(camera, calibration, tmp)
        assert "imu_shift_ms:=2.0" in args and "imu_hz:=600.0" in args and "--params-file" not in args
        params = yaml.safe_load(profile.read_text())["go2_follow_eis"]["ros__parameters"]
        assert params["edu_online"] is True and params["imu_hz"] == 600.0
        for value in ("edu1", str(profile)):
            os.environ["GO2_FOLLOW_EIS_PROFILE"] = value
            with patch.object(session, "get_package_share_directory", return_value=str(root)):
                config, args = session.preview_camera(camera, calibration, tmp)
            assert args == ["--params-file", str(profile), "-r", "/camera/imu/data_raw:=/imu/raw"]
            assert json.loads(config.read_text())["calibration"]["file"] == str(calibration)
            assert calibration.read_text() == source
        camera["imu"]["samples_per_frame"] = 5
        try:
            session.preview_camera(camera, calibration, tmp)
        except RuntimeError as error:
            assert "600 Hz" in str(error)
        else:
            raise AssertionError("EDU profile accepted an incompatible IMU rate")


def check_navigation_guard():
    script = Path(__file__).resolve().parents[1] / "scripts/person_follow_session.py"
    spec = importlib.util.spec_from_file_location("person_follow_session", script)
    session = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(session)
    check_preview_profile(session)
    launch_active = session.live_navigation_launch
    with tempfile.TemporaryDirectory() as tmp:
        proc = Path(tmp)
        cmdline = proc / "123" / "cmdline"
        cmdline.parent.mkdir()
        cmdline.write_bytes(b"python3\0/opt/ros/humble/bin/ros2\0launch\0bringup\0navigation_launch.py\0")
        assert launch_active(proc)
        cmdline.write_bytes(cmdline.read_bytes() + b"source:=replay\0")
        assert not launch_active(proc)
        cmdline.write_bytes(b"ros2\0launch\0/opt/bringup/launch/navigation_launch.py\0source:=live\0")
        assert launch_active(proc)
        cmdline.write_bytes(b"bash\0-c\0ros2 launch bringup navigation_launch.py\0")
        assert not launch_active(proc)

    cls = session.PersonFollowSession
    with patch.object(session, "live_navigation_launch", return_value=False) as launch, \
            patch.object(session, "navigation_service_busy", return_value=False) as service:
        node = Mock(active_at=time.monotonic(), failed=False, wait_for_manual=False, stop_deadline=0.0,
                    attempted=False, children=[], navigation_busy=None, next_navigation_check=0.0)
        node.get_subscriptions_info_by_topic.return_value = [Mock(node_name="vio_node")]
        node.status_timeout.side_effect = lambda: cls.status_timeout(node)
        node.check_navigation.side_effect = lambda now, starting: cls.check_navigation(node, now, starting)
        node.start_pipeline.side_effect = lambda: node.children.append(Mock())
        node.fail.side_effect = lambda reason: cls.fail(node, reason)
        cls.update(node)
        node.start_pipeline.assert_called_once()
        node.active_at -= 1
        cls.update(node)
        assert not node.alive_pub.publish.call_args.args[0].data and node.wait_for_manual
        node.stop.assert_called_once()
        node.children.clear()
        node.stop.reset_mock()
        for automatic in (True, False):
            cls.on_status(node, String(data=json.dumps({
                "person_follow_preview": True, "person_follow_enabled": automatic,
            })))
            cls.update(node)
            assert node.start_pipeline.call_count == (1 if automatic else 2)
        node.stop.reset_mock()
        node.start_pipeline.reset_mock()
        # The launch appears between systemd checks, before ROS sees any video.
        launch.return_value = True
        cls.update(node)
        node.stop.assert_called_once()
        assert node.busy_pub.publish.call_args.args[0].data
        node.children.clear()
        launch.return_value = False
        node.next_navigation_check = 0
        cls.on_status(node, String(data='{"person_follow_preview":false}'))
        cls.update(node)
        assert not node.busy_pub.publish.call_args.args[0].data
        node.start_pipeline.assert_not_called()
        # A new preview request must recheck systemd even inside the one-second polling interval.
        node.active_at = time.monotonic()
        service.return_value = True
        cls.update(node)
        assert node.navigation_busy
        node.start_pipeline.assert_not_called()
        node.get_subscriptions_info_by_topic.return_value = [Mock(node_name="navigation_bridge")]
        service.return_value = False
        node.next_navigation_check = 0
        cls.update(node)
        assert node.navigation_busy


def mock_policy(directory):
    # Mock motors copy each target straight back as feedback, without inertia
    # or ground contact. Keep them at the nominal pose during ownership tests.
    source = Path(__file__).resolve().parents[1] / "config/policies.yaml"
    config = yaml.safe_load(source.read_text())
    config["rl_policy"]["onnx_infer"]["policies"]["walk"]["action_scale"] = 0.0
    for mode in config["go2_modes"].values():
        if motion := mode.get("motion"):
            motion["path"] = str((source.parent / motion["path"]).resolve())
    path = Path(directory) / "policies.yaml"
    path.write_text(yaml.safe_dump(config))
    return path


def check(node, executable, models, scenario, directory):
    prefix = f"/follow_control_{os.getpid()}_{scenario}/"
    # Exercise the handoff while the simulated controller is in FixStand.
    args = [executable, "--ros-args", "-p", "backend:=mock", "-p", "teleop_source:=any",
            "-p", "person_follow_enabled:=true", "-p", "stand_duration_sec:=5.0",
            "-p", "motion_log_path:=/dev/null", "-p", f"model_path:={models}"]
    if scenario == "agent":
        args.extend(["-p", f"policy_config:={mock_policy(directory)}"])
    for topic in ("status", "web_alive", "sbus_slot", "sbus_alive", "set_mode_web", "set_mode_rc",
                  "person_follow/cmd_vel", "person_follow/navigation_busy", "person_follow/session_alive",
                  "person_follow/agent"):
        args.extend(["-r", f"/go2/{topic}:={prefix}{topic}"])
    args.extend(["-r", f"/cmd_vel_direct:={prefix}direct", "-r", f"/cmd_vel_web:={prefix}web_velocity"])
    state = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, prefix + "status", lambda m: state.update(json.loads(m.data)), qos)
    web = node.create_client(SetMode, prefix + "set_mode_web")
    radio = node.create_client(SetMode, prefix + "set_mode_rc")
    alive = node.create_publisher(Bool, prefix + "web_alive", 1)
    slot = node.create_publisher(Int32, prefix + "sbus_slot", 1)
    busy = node.create_publisher(Bool, prefix + "person_follow/navigation_busy", qos)
    health = node.create_publisher(Bool, prefix + "person_follow/session_alive", 1)
    commands = node.create_publisher(FollowVelocity, prefix + "person_follow/cmd_vel", 1)
    grants = node.create_publisher(AgentFollow, prefix + "person_follow/agent", 1)
    supervisor = node.create_timer(0.10, lambda: health.publish(Bool(data=True)))
    child = subprocess.Popen(args)

    def wait_for(condition, timeout=2):
        end = time.monotonic() + timeout
        while not condition():
            assert child.poll() is None, "mock control process exited"
            assert time.monotonic() < end, state
            rclpy.spin_once(node, timeout_sec=0.02)

    def mode(name, client=web, accepted=True):
        result = client.call_async(SetMode.Request(mode=name))
        wait_for(result.done)
        assert result.result().accepted == accepted, result.result().message

    def check_web_gate(allowed):
        seen = []
        subscriber = node.create_subscription(Twist, prefix + "direct", lambda m: seen.append(m.linear.x), 10)
        publisher = node.create_publisher(Twist, prefix + "web_velocity", 1)
        try:
            wait_for(lambda: publisher.get_subscription_count() and node.count_publishers(prefix + "direct"))
            command = Twist()
            command.linear.x = 0.125
            publisher.publish(command)
            if allowed:
                wait_for(lambda: 0.125 in seen)
                publisher.publish(Twist())
                wait_for(lambda: seen[-1] == 0.0)
            else:
                end = time.monotonic() + 0.25
                wait_for(lambda: time.monotonic() >= end)
                assert 0.125 not in seen, seen
        finally:
            node.destroy_publisher(publisher)
            node.destroy_subscription(subscriber)

    def send_velocity(session, age_ns=0):
        message = FollowVelocity(start_ns=session)
        stamp = node.get_clock().now()
        message.header.stamp = stamp.to_msg()
        message.observation_ns = stamp.nanoseconds - age_ns
        message.twist.linear.x = 0.3
        commands.publish(message)
        return stamp.nanoseconds

    def enter(automatic):
        heartbeat = node.create_timer(0.05, lambda: alive.publish(Bool(data=True)))
        try:
            wait_for(lambda: state["light_fault"] != "web_no_data")
            mode("person_follow" if automatic else "person_follow_preview")
            wait_for(lambda: state["person_follow_preview"] and state["person_follow_enabled"] == automatic)
            return state["person_follow_start_ns"]
        finally:
            node.destroy_timer(heartbeat)

    try:
        wait_for(lambda: web.service_is_ready() and radio.service_is_ready() and state
                 and health.get_subscription_count() and alive.get_subscription_count()
                 and slot.get_subscription_count() and commands.get_subscription_count(), timeout=15)
        assert state["backend"] == "mock"
        if scenario == "navigation":
            check_web_gate(True)
        if scenario == "agent":
            radio_alive = node.create_publisher(Bool, prefix + "sbus_alive", 1)
            selection = 6

            def radio_frame():
                slot.publish(Int32(data=selection))
                radio_alive.publish(Bool(data=True))

            frames = node.create_timer(0.04, radio_frame)
            wait_for(lambda: state["sbus_slot"] == selection and state["control_source"] == "sbus"
                     and state["person_follow_ready"]
                     and grants.get_subscription_count())
            check_web_gate(False)
            mode("ai_agent", radio)
            wait_for(lambda: state["mode"] == "walk" and state["ai_agent_enabled"], timeout=10)
            ticket = state["person_follow_ticket"]
            assert ticket > 0
            velocity = FollowVelocity()

            def renew(enable=True):
                grants.publish(AgentFollow(ticket=ticket, enable=enable, command=velocity,
                                           stamp_ns=node.get_clock().now().nanoseconds))

            # Withdrawal wins even if the first grant is still in transit.
            renew(False)
            wait_for(lambda: state["person_follow_ticket"] != ticket)
            grants_timer = node.create_timer(0.04, renew)
            end = time.monotonic() + 0.4
            wait_for(lambda: time.monotonic() >= end)
            assert not state["person_follow_enabled"] and state["ai_agent_enabled"]
            ticket = state["person_follow_ticket"]
            wait_for(lambda: state["person_follow_agent"])
            session = state["person_follow_start_ns"]
            assert session and state["ai_agent_enabled"]
            # No direct path for raw candidates, stale depth or a command from another session.
            raw = send_velocity(session)
            velocity.start_ns = session
            velocity.header.stamp = node.get_clock().now().to_msg()
            velocity.observation_ns = raw - 500_000_000
            velocity.twist.linear.x = 0.21
            end = time.monotonic() + 0.45
            wait_for(lambda: time.monotonic() >= end)
            assert state["person_follow_command_ns"] == 0
            fresh = node.get_clock().now()
            velocity.header.stamp = fresh.to_msg()
            velocity.observation_ns = fresh.nanoseconds
            wait_for(lambda: state["person_follow_command_ns"] == fresh.nanoseconds)
            renew(False)
            wait_for(lambda: not state["person_follow_enabled"])
            assert state["ai_agent_enabled"] and state["person_follow_ticket"] != ticket
            # The timer is still publishing the old ticket. It cannot silently reacquire.
            end = time.monotonic() + 0.4
            wait_for(lambda: time.monotonic() >= end)
            assert not state["person_follow_enabled"]
            ticket = state["person_follow_ticket"]
            wait_for(lambda: state["person_follow_agent"])
            assert state["person_follow_command_ns"] == 0
            # A short stall of the agent keeps the session. Losing it ends the session for good.
            session = state["person_follow_start_ns"]
            grants_timer.cancel()
            end = time.monotonic() + 0.5
            wait_for(lambda: time.monotonic() >= end)
            assert state["person_follow_agent"]
            grants_timer.reset()
            end = time.monotonic() + 0.8
            wait_for(lambda: time.monotonic() >= end)
            assert state["person_follow_agent"] and state["person_follow_start_ns"] == session
            grants_timer.cancel()
            wait_for(lambda: not state["person_follow_enabled"])
            assert state["ai_agent_enabled"] and state["person_follow_ticket"] != ticket
            ticket = state["person_follow_ticket"]
            grants_timer.reset()
            wait_for(lambda: state["person_follow_agent"])
            busy.publish(Bool(data=True))
            wait_for(lambda: not state["person_follow_enabled"])
            busy.publish(Bool(data=False))
            wait_for(lambda: not state["person_follow_navigation_busy"])
            assert not state["person_follow_enabled"]
            ticket = state["person_follow_ticket"]
            wait_for(lambda: state["person_follow_agent"])
            selection = 9
            wait_for(lambda: state["sbus_slot"] == selection)
            mode("walk", radio)
            wait_for(lambda: not state["ai_agent_enabled"] and not state["person_follow_enabled"])
            assert state["person_follow_ticket"] == 0
            selection = 6
            wait_for(lambda: state["sbus_slot"] == selection)
            mode("ai_agent", radio)
            wait_for(lambda: state["ai_agent_enabled"])
            end = time.monotonic() + 0.4
            wait_for(lambda: time.monotonic() >= end)
            assert state["person_follow_ticket"] != ticket and not state["person_follow_enabled"]
            node.destroy_timer(frames)
            node.destroy_timer(grants_timer)
            return
        mode("person_follow_preview", accepted=False)
        enter(False)
        enter(True)
        if scenario == "supervisor":
            supervisor.cancel()
            health.publish(Bool(data=False))
            wait_for(lambda: not state["person_follow_enabled"])
            assert state["person_follow_preview"] and not state["person_follow_start_ns"]
            mode("person_follow", accepted=False)
            supervisor.reset()
            health.publish(Bool(data=True))
            enter(True)
            supervisor.cancel()
            wait_for(lambda: not state["person_follow_preview"], timeout=3)
            assert not state["person_follow_enabled"]
            return
        if scenario == "handoff":
            previous = state["person_follow_start_ns"]
            frames = node.create_timer(0.05, lambda: slot.publish(Int32(data=11)))
            slot.publish(Int32(data=11))
            wait_for(lambda: state["control_source"] == "sbus" and not state["person_follow_enabled"])
            mode("person_follow", radio)
            wait_for(lambda: state["person_follow_enabled"])
            current = state["person_follow_start_ns"]
            assert current > previous
            # The previous owner can keep timestamping its cached target until
            # the next status tick. A fresh stamp alone must not grant motion.
            accepted = send_velocity(current)
            wait_for(lambda: state["person_follow_command_ns"] == accepted)
            # Separate status cycles so the depth-one subscriber sees each invalid input.
            for session, age_ns in ((previous, 0), (current, 260_000_000), (current, -1)):
                assert send_velocity(session, age_ns) > accepted
                state.clear()
                wait_for(lambda: bool(state))
                assert state["person_follow_command_ns"] == accepted
            node.destroy_timer(frames)
            wait_for(lambda: not state["person_follow_enabled"], timeout=0.85)
            assert state["control_source"] == "sbus" and not state["person_follow_preview"]
            mode("stand", accepted=False)
            mode("person_follow", radio, accepted=False)
            wait_for(lambda: state["control_source"] == "web")
            frames = node.create_timer(0.05, lambda: slot.publish(Int32(data=11)))
            wait_for(lambda: state["control_source"] == "sbus")
            mode("person_follow", radio)
            wait_for(lambda: state["person_follow_enabled"])
            busy.publish(Bool(data=True))
            wait_for(lambda: state["person_follow_navigation_busy"] and not state["person_follow_preview"])
            assert not state["person_follow_enabled"] and state["person_follow_start_ns"] == 0
            mode("person_follow", radio, accepted=False)
            busy.publish(Bool(data=False))
            wait_for(lambda: not state["person_follow_navigation_busy"])
            assert not state["person_follow_enabled"] and not state["person_follow_preview"]
            slot.publish(Int32(data=11))
            mode("person_follow", radio)
            wait_for(lambda: state["person_follow_enabled"])
            node.destroy_timer(frames)
            slot.publish(Int32(data=9))
            wait_for(lambda: not state["person_follow_enabled"])
            slot.publish(Int32(data=4))
            wait_for(lambda: state["control_source"] == "web")
            return
        if scenario == "navigation":
            enter(False)
            busy.publish(Bool(data=True))
            wait_for(lambda: state["person_follow_navigation_busy"] and not state["person_follow_preview"])
            busy.publish(Bool(data=False))
            wait_for(lambda: not state["person_follow_navigation_busy"])
            enter(False)
            enter(True)
            check_web_gate(False)
            mode("navigation")
            wait_for(lambda: state["navigation_enabled"] and not state["person_follow_preview"])
            assert not state["person_follow_enabled"]
            check_web_gate(False)
            mode("person_follow_preview", accepted=False)
            mode("ai_agent")
            wait_for(lambda: state["ai_agent_enabled"] and not state["navigation_enabled"])
            check_web_gate(False)
            return
        session = state["person_follow_start_ns"]
        # Cover both a negative web heartbeat and complete browser silence.
        alive.publish(Bool(data=False))
        wait_for(lambda: state["light_fault"] == "web_no_data")
        assert state["person_follow_enabled"] and state["person_follow_start_ns"] == session
        mode("person_follow_preview")
        wait_for(lambda: not state["person_follow_enabled"])
        mode("person_follow", accepted=False)
        session = enter(True)
        wait_for(lambda: state["light_fault"] == "web_no_data")
        assert state["person_follow_enabled"] and state["person_follow_start_ns"] == session
        deadline = time.monotonic() + 0.7
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            assert state["person_follow_enabled"] and state["person_follow_start_ns"] == session
        frames = node.create_timer(0.05, lambda: slot.publish(Int32(data=11)))
        wait_for(lambda: state["control_source"] == "sbus" and not state["person_follow_enabled"])
        mode("person_follow", radio)
        wait_for(lambda: state["person_follow_enabled"])
        node.destroy_timer(frames)
        slot.publish(Int32(data=9))
        wait_for(lambda: not state["person_follow_enabled"])
    finally:
        node.destroy_timer(supervisor)
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == "__main__":
    check_navigation_guard()
    rclpy.init(args=[])
    try:
        for scenario in ("agent", "supervisor", "handoff", "navigation", "browser"):
            control = rclpy.create_node("follow_control_test")
            try:
                with tempfile.TemporaryDirectory() as tmp:
                    check(control, sys.argv[1], sys.argv[2], scenario, tmp)
                print(f"PASS: {scenario}")
            finally:
                control.destroy_node()
    finally:
        rclpy.try_shutdown()
