# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
#
# SPDX-License-Identifier: Apache-2.0
"""隔离验证网页控制、摄像头预览与网络请求，不启动 ROS 或硬件。"""

import ast
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import os
from pathlib import Path
import runpy
import shutil
import signal
import subprocess
import threading
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.parse import urlsplit

try:
    import rclpy as ros_runtime
    from std_srvs.srv import Trigger
except ImportError:
    ros_runtime = None


source = Path(__file__).resolve().parents[1] / "scripts/web_teleop_server.py"
tree = ast.parse(source.read_text())
web_node = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == "Go2WebNode")
with patch.dict("sys.modules", {"dbus": Mock()}):
    network_module = runpy.run_path(str(source.with_name("go2_network.py")))
namespace = {"BaseHTTPRequestHandler": BaseHTTPRequestHandler, "json": json,
             "urlsplit": urlsplit, "CommandError": ValueError, "time": time, "Any": object,
             "HTTPConnection": HTTPConnection, "HTTPException": HTTPException,
             "APPLICATION_ID": "unitree-go2-sdk", "valid_robot_id": network_module["valid_robot_id"]}
namespace["MODES"] = ast.literal_eval(next(item.value for item in tree.body
    if isinstance(item, ast.Assign) and any(isinstance(target, ast.Name) and target.id == "MODES"
                                           for target in item.targets)))
namespace.update({"Path": Path, "os": os, "shutil": shutil, "signal": signal,
                  "subprocess": subprocess, "threading": threading, "tempfile": tempfile, "String": object})
camera_class = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == "Camera")
exec(compile(ast.Module(body=[camera_class], type_ignores=[]), str(source), "exec"), namespace)
Camera = namespace["Camera"]
namespace["math"] = math
for item in tree.body:
    if isinstance(item, ast.Assign) and any(getattr(t, "id", "") == "AXIS_LIMITS" for t in item.targets):
        namespace["AXIS_LIMITS"] = ast.literal_eval(item.value)
    if isinstance(item, ast.Assign) and getattr(item.targets[0], "id", "") in ("COMMAND_TIMEOUT", "STOP_REPEATS"):
        namespace[item.targets[0].id] = ast.literal_eval(item.value)
    if isinstance(item, ast.FunctionDef) and item.name in ("finite", "parse_axes"):
        exec(compile(ast.Module(body=[item], type_ignores=[]), str(source), "exec"), namespace)
for name in ("handler", "set_mode", "controller_ready", "update_lights", "follow_status", "follow_overlay",
             "follow_video", "publish_velocity"):
    method = next(item for item in web_node.body if isinstance(item, ast.FunctionDef) and item.name == name)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), "exec"), namespace)


class WebVelocityTests(unittest.TestCase):
    def setUp(self):
        self.node = SimpleNamespace(
            _lock=threading.Lock(), _velocity_at=0.0, _velocity=(0.2, 0.0, 0.0), _stop_repeats=0,
            _navigation_enabled=False, _ai_agent_enabled=False, shared_control=True,
            _lights={"control_source": "web", "person_follow_enabled": False},
            alive_pub=Mock(), velocity_pub=Mock(),
        )

    def tick(self, force=False):
        with patch.dict(namespace, Bool=SimpleNamespace, Twist=Mock):
            namespace["publish_velocity"](self.node, force)

    def test_idle_keeps_heartbeat_and_disconnect_repeats_stop(self):
        self.tick()
        self.node.velocity_pub.publish.assert_not_called()
        self.assertFalse(self.node.alive_pub.publish.call_args.args[0].data)
        self.node._velocity_at = time.monotonic()
        self.tick()
        self.assertTrue(self.node.alive_pub.publish.call_args.args[0].data)
        self.node._velocity_at -= 1
        for _ in range(8):
            self.tick()
        messages = self.node.velocity_pub.publish.call_args_list
        self.assertEqual([m.args[0].linear.x for m in messages], [0.2, 0.0, 0.0, 0.0])
        self.assertEqual(self.node.alive_pub.publish.call_count, 10)
        self.assertFalse(self.node.alive_pub.publish.call_args.args[0].data)
        self.tick(force=True)
        self.assertEqual(self.node.velocity_pub.publish.call_count, 5)
        self.node._velocity_at = time.monotonic()
        self.tick()
        self.assertEqual(self.node.velocity_pub.publish.call_args.args[0].linear.x, 0.2)

    def test_handoff_does_not_replay_timeout_or_override_another_owner(self):
        self.node._velocity_at = time.monotonic()
        self.tick()
        self.node.velocity_pub.reset_mock()
        self.node._navigation_enabled = True
        self.tick()
        self.node._navigation_enabled = False
        self.node._velocity_at = 0.0
        self.tick()
        self.node._ai_agent_enabled = True
        self.tick()
        self.node._ai_agent_enabled = False
        self.node._lights["person_follow_enabled"] = True
        self.tick(force=True)
        self.node._lights.update(person_follow_enabled=False, control_source="sbus")
        self.tick(force=True)
        self.node.velocity_pub.publish.assert_not_called()


class ControllerReadyTests(unittest.TestCase):
    def setUp(self):
        self.ros = Mock()
        self.ros.ok.return_value = True
        self.node = SimpleNamespace(_closing=False, context=object(), mode_client=Mock(),
                                    _status_received_at=time.monotonic())
        self.node.mode_client.service_is_ready.return_value = True

    def ready(self):
        with patch.dict(namespace, {"rclpy": self.ros}):
            return namespace["controller_ready"](self.node)

    def test_shutdown_does_not_access_destroyed_client(self):
        self.node._closing = True
        self.assertFalse(self.ready())
        self.node._closing = False
        self.ros.ok.return_value = False
        self.assertFalse(self.ready())
        self.node.mode_client.service_is_ready.assert_not_called()

    def test_context_shutdown_during_client_query_returns_disconnected(self):
        self.ros.ok.side_effect = [True, False]
        self.node.mode_client.service_is_ready.side_effect = RuntimeError("rcl node context is invalid")
        self.assertFalse(self.ready())

    def test_active_context_errors_are_reported(self):
        self.node.mode_client.service_is_ready.side_effect = RuntimeError("unexpected service error")
        with self.assertRaisesRegex(RuntimeError, "unexpected service error"):
            self.ready()

    def test_live_client_requires_fresh_status(self):
        self.assertTrue(self.ready())
        self.node._status_received_at = time.monotonic() - 4
        self.assertFalse(self.ready())

    @unittest.skipIf(ros_runtime is None, "requires the ROS 2 Python runtime")
    def test_real_client_context_shutdown_during_query(self):
        context = ros_runtime.Context()
        with patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "1"}):
            ros_runtime.init(args=[], context=context, domain_id=196)
        real_node = ros_runtime.create_node("web_shutdown_context_test", context=context)
        client = real_node.create_client(Trigger, "/go2_test/shutdown")
        try:
            ros_runtime.shutdown(context=context)
            # Exercise the native ROS exception, including its actual inheritance.
            with self.assertRaises(RuntimeError):
                client.service_is_ready()
            self.node.context = context
            self.node.mode_client = client
            self.ros.ok.side_effect = [True, False]
            self.assertFalse(self.ready())
        finally:
            real_node.destroy_node()
            if context.ok():
                ros_runtime.shutdown(context=context)

    @unittest.skipIf(ros_runtime is None, "requires the ROS 2 Python runtime")
    def test_real_client_destroyed_during_query(self):
        context = ros_runtime.Context()
        with patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "1"}):
            ros_runtime.init(args=[], context=context, domain_id=196)
        real_node = ros_runtime.create_node("web_shutdown_handle_test", context=context)
        client = real_node.create_client(Trigger, "/go2_test/shutdown")
        try:
            def close_then_query():
                self.node._closing = True
                real_node.destroy_client(client)
                return client.service_is_ready()

            self.node.context = context
            self.node.mode_client = SimpleNamespace(service_is_ready=close_then_query)
            self.assertFalse(self.ready())
        finally:
            real_node.destroy_node()
            if context.ok():
                ros_runtime.shutdown(context=context)


class StatusUpdateTests(unittest.TestCase):
    def setUp(self):
        self.lights = {"control_source": "web", "white_light_enabled": True, "sbus_slot": 0}
        self.node = SimpleNamespace(
            _lock=threading.Lock(), _lights=self.lights.copy(), shared_control=True,
            _status_received_at=1.0, _navigation_enabled=True, _ai_agent_enabled=False,
            _velocity=(0.1, 0.0, 0.0), _velocity_at=2.0,
        )
        self.status = {"control_source": "sbus", "navigation_enabled": False, "ai_agent_enabled": True}

    def test_settled_history_requires_continuous_web_control(self):
        self.node._settled_since = None

        def update(now, **changes):
            state = dict(self.status, control_source="web", settled=True, ai_agent_enabled=False)
            state.update(changes)
            with patch.object(time, "monotonic", return_value=now):
                namespace["update_lights"](self.node, SimpleNamespace(data=json.dumps(state)))
            return self.node._settled_since

        for t in (2.0, 2.2, 2.4, 2.6):
            self.assertEqual(update(t), 2.0)
        self.assertEqual(update(3.5), 3.5)
        self.assertIsNone(update(3.6, control_source="sbus"))
        self.assertIsNone(update(3.8, settled=False))

    def test_invalid_status_preserves_last_valid_state(self):
        for payload in (
            "{", "null", "[]", '"go2"', "{}", '{"control_source": "sbus"}',
            json.dumps({**self.status, "control_source": "unknown"}),
            json.dumps({**self.status, "navigation_enabled": "false"}),
            json.dumps({**self.status, "sbus_slot": True}),
        ):
            with self.subTest(payload=payload):
                namespace["update_lights"](self.node, SimpleNamespace(data=payload))
                self.assertEqual(self.node._status_received_at, 1.0)
                self.assertEqual(self.node._lights, self.lights)
                self.assertTrue(self.node._navigation_enabled)
                self.assertFalse(self.node._ai_agent_enabled)
                self.assertEqual(self.node._velocity, (0.1, 0.0, 0.0))
                self.assertEqual(self.node._velocity_at, 2.0)

    def test_valid_status_updates_control_and_clears_stale_joystick_input(self):
        message = SimpleNamespace(data=json.dumps({**self.status, "sbus_slot": 2}))
        with patch.object(time, "monotonic", return_value=3.0):
            namespace["update_lights"](self.node, message)
        self.assertEqual(self.node._status_received_at, 3.0)
        self.assertEqual(self.node._lights, {**self.lights, "control_source": "sbus", "sbus_slot": 2})
        self.assertFalse(self.node._navigation_enabled)
        self.assertTrue(self.node._ai_agent_enabled)
        self.assertEqual(self.node._velocity, (0.0, 0.0, 0.0))
        self.assertEqual(self.node._velocity_at, 0.0)


class CameraTests(unittest.TestCase):
    def test_video_release_does_not_acknowledge_gateway_failure(self):
        client = Mock()
        response = client.getresponse.return_value
        response.read.return_value = b""
        with patch.dict(namespace, HTTPConnection=Mock(return_value=client)):
            for code in (204, 404, 410, 500, 503):
                response.status = code
                status, body = namespace["follow_video"](Mock(), {"close": "a" * 32})
                self.assertEqual(status, 200 if code < 500 else 503)
                self.assertEqual(bool(body.get("ok")), code < 500)
                client.request.assert_called_with("DELETE", "/whep/" + "a" * 32)

    def test_missing_usb_camera_reports_cause_without_starting_processes(self):
        camera = Camera()
        with patch.object(camera, "_candidates", return_value=[]), patch.object(subprocess, "Popen") as start:
            self.assertFalse(camera.set_enabled(True))
            self.assertIn("未识别到 USB 摄像头", camera.status()["message"])
            start.assert_not_called()
        camera.close()
        self.assertFalse(camera.status()["enabled"])

    def test_missing_runtime_reports_dependencies(self):
        camera = Camera()
        with patch.object(camera, "_candidates", return_value=["/dev/video1"]), \
                patch.object(shutil, "which", return_value=None), patch.object(subprocess, "Popen") as start:
            self.assertFalse(camera.set_enabled(True))
            self.assertIn("MediaMTX", camera.status()["message"])
            start.assert_not_called()

    def test_publisher_failure_stops_server_and_keeps_diagnostic(self):
        camera = Camera()
        publisher = Mock(pid=999999, returncode=1)
        publisher.poll.return_value = 1
        server = Mock(pid=999998)
        server.poll.return_value = None
        camera._processes = [server, publisher]
        log = namespace["tempfile"].TemporaryFile()
        log.write(b"USB disconnected")
        log.flush()
        camera._logs = [log]
        with patch.object(os, "killpg") as kill:
            state = camera.status()
            self.assertFalse(state["enabled"])
            self.assertIn("USB disconnected", state["message"])
            kill.assert_called_once_with(server.pid, signal.SIGTERM)
            server.wait.assert_called_once_with(timeout=1)
        self.assertTrue(log.closed)
        self.assertEqual(camera._processes, [])

    def test_preview_publisher_matches_server_without_navigation_rtsp_port(self):
        camera = Camera()

        def start(*_args, **_kwargs):
            process = Mock(pid=999999)
            process.poll.return_value = None
            return process

        connection = Mock()
        connection.getresponse.return_value.status = 200
        inherited = {
            "MTX_RTSPADDRESS": ":8554", "MTX_PATHS_UNWANTED_SOURCE": "publisher",
            "MTX_RUNONCONNECT": "unexpected-command", "RTSP_CONFKEY": "unrelated-key",
            "RTSP_RTSPADDRESS": ":8555", "GO2_PREVIEW_TEST_MARKER": "preserved",
        }
        with patch.object(camera, "_candidates", return_value=["/dev/video3"]), \
                patch.object(shutil, "which", return_value="/usr/bin/executable"), \
                patch.object(subprocess, "Popen", side_effect=start) as popen, \
                patch.object(camera, "_ready", return_value=True), \
                patch.dict(namespace, {"HTTPConnection": Mock(return_value=connection)}), \
                patch.dict(os.environ, inherited), patch.object(os, "killpg"), \
                patch.object(threading, "Thread") as thread:
            try:
                for cycle in range(2):
                    previous_stop = camera._watch_stop
                    self.assertTrue(camera.set_enabled(True))
                    self.assertTrue(camera.set_enabled(True))
                    self.assertEqual(popen.call_count, 2 * (cycle + 1))
                    self.assertEqual(thread.call_count, cycle + 1)
                    self.assertIsNot(camera._watch_stop, previous_stop)
                    server, publisher = popen.call_args_list[-2:]
                    self.assertEqual(server.args[0], ["mediamtx", "/dev/null"])
                    env = server.kwargs["env"]
                    self.assertEqual(env["MTX_APIADDRESS"], "127.0.0.1:9997")
                    self.assertEqual(env["MTX_WEBRTCADDRESS"], ":8889")
                    self.assertEqual(env["MTX_WEBRTCLOCALUDPADDRESS"], ":8189")
                    self.assertEqual(env["MTX_RTSPTRANSPORTS"], "tcp")
                    self.assertEqual(env["MTX_PATHS_CAMERA_SOURCE"], "publisher")
                    self.assertEqual(env["GO2_PREVIEW_TEST_MARKER"], "preserved")
                    for key, value in inherited.items():
                        self.assertEqual(os.environ[key], value)
                        if key not in ("MTX_RTSPADDRESS", "GO2_PREVIEW_TEST_MARKER"):
                            self.assertNotIn(key, env)
                    destination = urlsplit(publisher.args[0][-1])
                    self.assertEqual(destination.netloc, env["MTX_RTSPADDRESS"])
                    self.assertEqual(destination.port, 18554)
                    self.assertEqual(destination.path, "/camera")
                    self.assertIn("h264_stcodec", publisher.args[0])
                    logs, processes = list(camera._logs), list(camera._processes)
                    self.assertFalse(camera.set_enabled(False))
                    self.assertTrue(camera._watch_stop.is_set())
                    self.assertTrue(all(log.closed for log in logs))
                    for process in processes:
                        process.wait.assert_called_once_with(timeout=1)
                    self.assertEqual(camera._processes, [])
                    self.assertEqual(camera._logs, [])
                    self.assertIsNone(camera._active_device)
            finally:
                camera.close()

    def test_preview_stops_after_browser_leaves_or_never_connects(self):
        for readers, clock in (([[], []], [0, 5, 16]), ([[{"type": "webRTCSession"}], []], [0, 10, 26])):
            with self.subTest(readers=readers):
                camera = Camera()
                process = Mock(pid=999999)
                process.poll.return_value = None
                camera._processes = [process, process]
                connection = Mock()
                connection.getresponse.return_value.status = 200
                connection.getresponse.return_value.read.side_effect = [
                    json.dumps({"readers": value}).encode() for value in readers
                ]
                with patch.dict(namespace, {"HTTPConnection": Mock(return_value=connection)}), \
                        patch.object(time, "monotonic", side_effect=clock), \
                        patch.object(camera._watch_stop, "wait", return_value=False), \
                        patch.object(os, "killpg"):
                    camera._watch_viewers(camera._watch_stop)
                self.assertFalse(camera.status()["enabled"])
                self.assertTrue(camera._watch_stop.is_set())

    def test_previous_monitor_cannot_stop_reopened_camera(self):
        camera = Camera()
        previous = camera._watch_stop
        process = Mock()
        process.poll.return_value = None
        camera._processes = [process, process]
        connection = Mock()
        response = Mock(status=200)
        response.read.return_value = b'{"readers": []}'

        def reopens():
            camera._watch_stop = threading.Event()
            return response

        connection.getresponse.side_effect = reopens
        with patch.dict(namespace, {"HTTPConnection": Mock(return_value=connection)}), \
                patch.object(previous, "wait", return_value=False), \
                patch.object(time, "monotonic", side_effect=[0, 100]), \
                patch.object(os, "killpg") as kill:
            camera._watch_viewers(previous)
        kill.assert_not_called()
        self.assertTrue(camera.status()["enabled"])


class WifiStartupTests(unittest.TestCase):
    def test_network_guard(self):
        check = network_module["check_network_idle"]
        idle = {"control_source": "web", "settled": True,
                "connected": True, "person_follow_enabled": False, "person_follow_preview": False,
                "person_follow_navigation_busy": False, "calibration_active": False, "ai_agent_enabled": False,
                "navigation_enabled": False, "velocity": [0.0] * 3, "axes": [0.0] * 3}
        with patch.dict(check.__globals__, {"urlopen": Mock(side_effect=ConnectionRefusedError())}):
            check(idle)
            for source in ("sbus", "terminal", None):
                with self.assertRaises(ValueError):
                    check(dict(idle, control_source=source))
            for settled in (False, None):
                with self.assertRaises(ValueError):
                    check(dict(idle, settled=settled))
            for key in ("ai_agent_enabled", "person_follow_preview", "calibration_active", "navigation_enabled"):
                with self.assertRaises(ValueError):
                    check({**idle, key: True})
            with self.assertRaises(ValueError):
                check(dict(idle, axes=[0.1, 0, 0]))
        with patch.dict(check.__globals__, {"urlopen": Mock(side_effect=TimeoutError())}):
            with self.assertRaises(ValueError):
                check(idle)
            for source in ("sbus", "terminal", None):
                with self.assertRaises(ValueError):
                    check(dict(idle, control_source=source))
            for settled in (False, None):
                with self.assertRaises(ValueError):
                    check(dict(idle, settled=settled))

    def test_mode_changes_close_old_membership_even_after_address_removal(self):
        cls = network_module["RobotNetwork"]
        net = cls.__new__(cls)
        net._lock, net._peers = threading.Lock(), {}
        net._bus, net._wifi_device = Mock(), Mock()
        net._group = net._device_group = None
        net._socket, net.logger = Mock(), Mock()
        net.mode, net._ap_ssid, net._wifi_connected = "wifi", "AP", True
        net.address, net.interface = "192.0.2.1", "wlan0"
        env = cls._refresh_wifi.__globals__
        sock = env["socket"]
        with patch.object(sock, "socket", side_effect=lambda *a: Mock()), \
                patch.object(env["dbus"], "Interface") as iface:
            for mode, ip in ((3, "192.0.2.2"), (2, "192.0.2.1")) * 2:
                previous = net._socket
                net._wifi_device.Get.side_effect = ["/ip", "/ap", mode]
                iface.return_value.Get.side_effect = [[{"address": ip, "prefix": 24}], b"Wi-Fi"]
                net._refresh_wifi()
                previous.close.assert_called_once()
                self.assertEqual(net.address, ip)
                joins = [c for c in net._socket.setsockopt.call_args_list
                         if c.args[:2] == (sock.IPPROTO_IP, sock.IP_ADD_MEMBERSHIP)]
                self.assertEqual(len(joins), int(mode == 2))

    def test_wifi_reconnect_uses_device_record_even_when_another_robot_wins(self):
        cls = network_module["RobotNetwork"]
        net = cls.__new__(cls)
        net.robot, net.mode = "dog-B", "wifi"
        net._lock, net._peers = threading.Lock(), {"dog-A": {}}
        net._group, net._device_group = Mock(), None
        net._started_at = net._last_claim = 0
        net._publish = Mock()
        net._elect()
        self.assertIsNone(net._group)
        model = network_module["NetworkSwitch"]
        sw = model.__new__(model)
        sw.robot, sw.address, sw.ssid = net.robot, "192.0.2.1", {"wifi": "Home", "ap": "AP"}
        sw.source, sw.target = "ap", "wifi"
        host = sw.describe()["host"]
        net._publish.assert_called_once_with(host, None)
        self.assertNotEqual(host, "go2-sdk.local")
        self.assertNotEqual(host, network_module["robot_hostname"]("dog-b"))

    def test_network_switch_rollback(self):
        switch = network_module["NetworkSwitch"]
        obj = switch.__new__(switch)
        obj.source, obj.target = "wifi", "ap"
        obj.uuid = {"wifi": "id"}
        obj.active = Mock(return_value=("id", "192.0.2.1"))
        obj.activate = Mock()
        with tempfile.TemporaryDirectory() as td:
            obj.dropin = Path(td) / "network.conf"
            obj.dropin.write_text("original")
            reload_service = Mock(side_effect=[RuntimeError("reload failed"), None])
            with patch.dict(switch.apply.__globals__, {"command": reload_service}):
                with self.assertRaises(RuntimeError):
                    obj.apply()
            self.assertEqual(obj.dropin.read_text(), "original")
            self.assertEqual([c.args for c in obj.activate.call_args_list], [("ap",), ("wifi",)])

    def test_wait_for_address_during_dhcp(self):
        network_type = network_module["RobotNetwork"]
        network = network_type.__new__(network_type)
        network.interface = "wlan0"
        address = {"scope": "global", "local": "192.0.2.3", "prefixlen": 24}
        responses = ["[]", '[{"addr_info":[]}]', json.dumps([{"addr_info": [address]}])]
        with patch.dict(network_type._wait_for_address.__globals__, {"command": Mock(side_effect=responses)}), \
                patch.object(time, "sleep") as sleep:
            self.assertEqual(network._wait_for_address(), address)
            self.assertEqual(sleep.call_count, 2)
        with patch.dict(network_type._wait_for_address.__globals__, {"command": Mock(return_value="[]")}), \
                patch.object(time, "monotonic", side_effect=[0, 11]):
            with self.assertRaisesRegex(RuntimeError, "No IPv4 address on wlan0"):
                network._wait_for_address()

    def test_ap_name_updates_new_and_existing_profiles(self):
        network_type = network_module["RobotNetwork"]
        globals_ = network_type.__init__.__globals__
        for existing, socket_failure in ((False, False), (True, False), (True, True)):
            with self.subTest(existing=existing, socket_failure=socket_failure):
                state = {"ssid": "OldHotspot"}

                def command(*args):
                    if args[1:4] == ("-t", "-f", "DEVICE,TYPE"):
                        return "wlan0:wifi"
                    if args[1:3] == ("-g", "GENERAL.CON-UUID"):
                        return "wifi-uuid"
                    if args[1:3] == ("-g", "NAME"):
                        return "go2-sdk-ap-robot-a" if existing else ""
                    if args[1:3] == ("-g", "connection.uuid"):
                        return "ap-uuid"
                    if args[1:3] == ("connection", "modify") and "802-11-wireless.ssid" in args:
                        state["ssid"] = args[args.index("802-11-wireless.ssid") + 1]
                    if args[0] == "ip":
                        return json.dumps([{"addr_info": [
                            {"scope": "global", "local": "10.0.91.250", "prefixlen": 23},
                        ]}])
                    return ""

                command_mock = Mock(side_effect=command)
                settings = Mock()
                route = ("224.0.0.251/32", "dev", "wlan0", "src", "10.0.91.250")
                cleanup = [
                    unittest.mock.call("ip", "-4", "route", "del", *route),
                    unittest.mock.call("nmcli", "connection", "up", "uuid", "wifi-uuid"),
                ]
                with patch.dict(globals_, {"command": command_mock, "open": Mock(return_value=Mock())}), \
                        patch.object(globals_["fcntl"], "flock"), \
                        patch.object(globals_["socket"], "socket",
                                     side_effect=OSError("socket failed") if socket_failure else None), \
                        patch.object(globals_["dbus"], "Interface", return_value=settings), \
                        patch.object(globals_["dbus"], "Dictionary", side_effect=lambda value, **_: value), \
                        patch.object(globals_["dbus"], "ByteArray", side_effect=bytes):
                    if socket_failure:
                        with self.assertRaisesRegex(OSError, "socket failed"):
                            network_type("robot-a", "ap", 8082, "10.0.91.250/23", "", "go2control",
                                         lambda: True, Mock(), ap_ssid="NewHotspot")
                        self.assertEqual(command_mock.call_args_list[-2:], cleanup)
                        continue
                    manager = network_type("robot-a", "ap", 8082, "10.0.91.250/23", "", "go2control",
                                           lambda: True, Mock(), ap_ssid="NewHotspot")
                    try:
                        self.assertEqual(state["ssid"], "NewHotspot")
                        self.assertEqual(manager.ssid, state["ssid"])
                        self.assertEqual(manager._restore_connection, "wifi-uuid")
                        command_mock.assert_any_call("ip", "-4", "route", "replace", *route)
                        self.assertFalse(any(call.args[1:3] == ("connection", "add")
                                             for call in command_mock.call_args_list))
                        self.assertEqual(settings.AddConnection.call_count, 0 if existing else 1)
                        if not existing:
                            profile = settings.AddConnection.call_args.args[0]
                            self.assertEqual(profile["802-11-wireless"], {"ssid": b"NewHotspot", "mode": "ap"})
                            self.assertEqual(profile["connection"]["interface-name"], "wlan0")
                            self.assertFalse(profile["connection"]["autoconnect"])
                            self.assertEqual(profile["ipv4"]["method"], "shared")
                    finally:
                        manager.close()
                    self.assertEqual(command_mock.call_args_list[-2:], cleanup)

    def test_sdk_discovery_rejects_legacy_and_unrelated_peers(self):
        with patch.dict("sys.modules", {"dbus": Mock()}):
            module = runpy.run_path(str(source.with_name("go2_network.py")))
        network = module["RobotNetwork"].__new__(module["RobotNetwork"])
        network.robot = "robot-a"
        network.name = "Local robot"
        network.ready = lambda: True
        network.ssid = "Test Wi-Fi"
        network.mode = "wifi"
        network.hostname = "go2-sdk.local"
        network.subnet = ipaddress.ip_network("192.168.1.0/24")
        network._lock = threading.Lock()
        network._peers = {}
        packet = {"protocol": "go2-sdk-web-1", "robot": "robot-b", "port": 8082,
                  "network_mode": "wifi", "hostname": "go2-sdk.local", "connected": True}
        for changed in ({"protocol": "go2-web-1"}, {"hostname": "go2.local"},
                        {"robot": "../robot"}, {"robot": ""}, {"robot": ["bad"]}):
            network._receive(json.dumps({**packet, **changed}).encode(), "192.168.1.20")
            self.assertIsNone(network.endpoint("robot-b"))
        network._receive(json.dumps(packet).encode(), "192.168.1.20")
        self.assertEqual(network.endpoint("robot-b"), ("192.168.1.20", 8082))
        self.assertEqual([row["robot"] for row in network.devices()], ["robot-a", "robot-b"])
        self.assertEqual(network.devices()[0]["name"], "Local robot")
        packet.update(robot="custom_robot-003", name="Third robot")
        network._receive(json.dumps(packet).encode(), "192.168.1.21")
        devices = {row["robot"]: row for row in network.devices()}
        self.assertEqual(devices["custom_robot-003"]["name"], "Third robot")
        self.assertTrue(devices["custom_robot-003"]["connected"])

    def test_unavailable_preferred_wifi_preserves_current_or_uses_fallback(self):
        with patch.dict("sys.modules", {"dbus": Mock()}):
            network_type = runpy.run_path(str(source.with_name("go2_network.py")))["RobotNetwork"]
        globals_ = network_type.__init__.__globals__
        for failure, active, expected_fallback in (
            ("modify", "current-uuid", False),
            ("modify", "--", True),
            ("up", "current-uuid", False),
            ("timeout", "current-uuid", False),
            (None, "current-uuid", False),
            ("empty", "current-uuid", False),
            ("empty", "--", True),
        ):
            with self.subTest(failure=failure, active=active):
                state = {"active": active}

                def command(*args):
                    if args[1:4] == ("-t", "-f", "DEVICE,TYPE"):
                        return "wlan0:wifi"
                    if args[1:3] == ("-g", "GENERAL.CON-UUID"):
                        return state["active"]
                    if args[1:3] == ("-g", "GENERAL.CONNECTION"):
                        return "Current Wi-Fi"
                    if args[1:3] == ("connection", "modify"):
                        if failure == "modify":
                            raise RuntimeError("unknown connection JDSK")
                        if failure == "timeout":
                            raise subprocess.TimeoutExpired(args, 30)
                    if args[1:5] == ("--wait", "20", "connection", "up"):
                        if failure == "up":
                            raise RuntimeError("preferred network unavailable")
                        state["active"] = "preferred-uuid"
                    if args[1:3] == ("-g", "802-11-wireless.ssid"):
                        return "Connected Wi-Fi"
                    if args[0] == "ip":
                        return json.dumps([{"addr_info": [
                            {"scope": "global", "local": "192.168.1.10", "prefixlen": 24},
                        ]}])
                    return ""

                def fallback(_network, preferred):
                    self.assertEqual(preferred, "" if failure == "empty" else "JDSK")
                    state["active"] = "fallback-uuid"

                command_mock = Mock(side_effect=command)
                with patch.dict(globals_, {"command": command_mock, "open": Mock(return_value=Mock())}), \
                        patch.object(globals_["fcntl"], "flock"), \
                        patch.object(globals_["socket"], "socket"), \
                        patch.object(network_type, "_connect_fallback", autospec=True,
                                     side_effect=fallback) as connect_fallback:
                    network = network_type("robot-a", "wifi", 8080, "10.0.91.250/23",
                                           "" if failure == "empty" else "JDSK",
                                           "go2control", lambda: True, Mock())
                    try:
                        self.assertEqual(network.address, "192.168.1.10")
                        self.assertEqual(connect_fallback.called, expected_fallback)
                        if failure == "empty":
                            self.assertFalse(any("" in call.args for call in command_mock.call_args_list))
                        if failure in ("modify", "timeout"):
                            self.assertNotIn(unittest.mock.call(
                                "nmcli", "--wait", "20", "connection", "up", "JDSK", "ifname", "wlan0"
                            ), command_mock.call_args_list)
                    finally:
                        network.close()
                    self.assertFalse(any(call.args[:3] == ("ip", "-4", "route")
                                         for call in command_mock.call_args_list))


class WebHttpTests(unittest.TestCase):
    def setUp(self):
        self.camera = Mock()
        self.camera.status.return_value = {"enabled": False, "message": ""}
        self.ready = Mock(return_value=True)
        self.network = Mock()
        self.network.address = "192.168.1.20"
        self.node = SimpleNamespace(
            robot="robot-b", web_root=source.parent,
            camera=self.camera, controller_ready=self.ready, network=self.network, get_logger=lambda: Mock(),
            status=lambda: {"application": "unitree-go2-sdk", "robot": "robot-b", "connected": self.ready()},
            stop=Mock(),
        )
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), namespace["handler"](self.node))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def request(self, suffix, payload=None, headers=None):
        connection = HTTPConnection(*self.server.server_address, timeout=3)
        body = None if payload is None else json.dumps(payload)
        try:
            path = suffix if suffix.startswith("/") else "/api/robots/robot-b/" + suffix
            connection.request("GET" if body is None else "POST", path,
                               body=body, headers={"X-Go2-Application": "unitree-go2-sdk", **(headers or {})})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_network_switch_requires_local_identity_and_origin(self):
        url = "/api/network"
        host = "http://%s:%s" % self.server.server_address
        headers = {"X-Go2-Robot": self.node.robot, "Content-Type": "application/json", "Origin": host}
        self.network.switch_info.return_value = {"target": "ap"}
        self.assertEqual(self.request(url)[0], 409)
        self.assertEqual(self.request(url, headers=headers), (200, {"target": "ap"}))
        self.assertEqual(self.request(url, {}, dict(headers, Origin="http://other"))[0], 403)
        self.network.switch.assert_not_called()
        data = {"robot": self.node.robot, "target": "ap", "name": "test", "confirmed": True}
        self.assertEqual(self.request(url, data, headers)[0], 202)
        self.network.switch.assert_called_once_with(data, self.node.status)

    def test_webrtc_network_failure_returns_json_and_allows_retry(self):
        self.node.control = Mock()
        answer = {"type": "answer", "sdp": "test-answer"}
        self.node.control.answer.side_effect = [OSError(19, "No such device"), answer]
        offer = {"type": "offer", "sdp": "test-offer"}
        self.assertEqual(self.request("rtc/offer", offer), (503, {"error": "WebRTC network unavailable"}))
        self.assertEqual(self.request("rtc/offer", offer), (200, answer))

    def test_camera_can_be_closed_when_motion_controller_is_offline(self):
        self.ready.return_value = False
        for prefix in ("", "/api/"):
            with self.subTest(prefix=prefix):
                self.camera.set_enabled.reset_mock()
                self.assertEqual(self.request(prefix + "camera/status"), (200, self.camera.status()))
                self.assertEqual(self.request(prefix + "camera/toggle", {"enabled": False})[0], 200)
                self.camera.set_enabled.assert_called_once_with(False)
                self.camera.set_enabled.reset_mock()
                self.assertEqual(self.request(prefix + "camera/toggle", {"enabled": True})[0], 503)
                self.camera.set_enabled.assert_not_called()

    def test_camera_preview_returns_player_address(self):
        self.camera.set_enabled.return_value = True
        self.camera.status.return_value = {"enabled": True, "webrtc_port": 8889}
        for prefix in ("", "/api/"):
            with self.subTest(prefix=prefix):
                self.camera.set_enabled.reset_mock()
                self.assertEqual(self.request(prefix + "camera/toggle", {"enabled": True}),
                                 (200, {"enabled": True, "webrtc_port": 8889, "webrtc_host": "192.168.1.20"}))
                self.camera.set_enabled.assert_called_once_with(True)

    def test_camera_toggle_rejects_invalid_payload(self):
        for payload in ({}, {"enabled": "yes"}, [], {"enabled": 1}):
            self.assertEqual(self.request("camera/toggle", payload)[0], 400)
        self.camera.set_enabled.assert_not_called()

    def test_missing_camera_returns_actionable_failure(self):
        self.camera.set_enabled.return_value = False
        self.camera.status.return_value = {"enabled": False, "message": "未识别到 USB 摄像头"}
        self.assertEqual(self.request("camera/toggle", {"enabled": True}),
                         (503, {"error": "未识别到 USB 摄像头"}))

    def test_http_joystick_checks_identity_and_respects_receiver(self):
        self.node.shared_control = True
        self.node._lock = threading.Lock()
        self.node._lights = {"control_source": "web"}
        self.node.set_velocity = Mock()
        command = {"axes": [.5, -.1, .2]}
        self.assertEqual(self.request("command", command, {"X-Go2-Robot": "another"})[0], 409)
        self.node.set_velocity.assert_not_called()
        status, ack = self.request("command", command, {"X-Go2-Robot": "robot-b"})
        self.assertEqual(status, 200)
        self.assertEqual((ack["application"], ack["robot"], ack["control_source"], ack["accepted"]),
                         ("unitree-go2-sdk", "robot-b", "web", True))
        self.node.set_velocity.assert_called_once_with((.5, -.1, .2))
        self.node._lights["control_source"] = "sbus"
        status, ack = self.request("command", command)
        self.assertEqual((status, ack["accepted"], ack["control_source"]), (200, False, "sbus"))
        self.node.set_velocity.assert_called_with((0., 0., 0.))

    def test_supermimic_uses_rough_policy_and_restores_web_input(self):
        self.node._lock = threading.Lock()
        self.node.shared_control = False
        self.node._navigation_enabled = True
        self.node._ai_agent_enabled = True
        self.node.mode_client = Mock()
        self.node.set_mode = lambda mode: namespace["set_mode"](self.node, mode)
        future = self.node.mode_client.call_async.return_value
        future.result.return_value = SimpleNamespace(accepted=True, message="ok")
        future.add_done_callback.side_effect = lambda done: done(future)
        with patch.dict(namespace, {"SetMode": SimpleNamespace(Request=SimpleNamespace)}):
            for mode in ("navigation", "ai_agent", "supermimic_rough"):
                with self.subTest(mode=mode):
                    self.assertEqual(self.request("mode", {"mode": mode}),
                                     (200, {"accepted": True, "message": "ok"}))
                    self.assertEqual(self.node.mode_client.call_async.call_args.args[0].mode, mode)
                    self.assertEqual(self.node._navigation_enabled, mode == "navigation")
                    self.assertEqual(self.node._ai_agent_enabled, mode == "ai_agent")

    def test_uwb_button_and_range_hint(self):
        self.node._lock = threading.Lock()
        self.node.uwb_pub = Mock()
        self.node._lights = {"person_follow_preview": True, "person_follow_enabled": True}
        with patch.dict(namespace, {"Bool": SimpleNamespace}):
            self.assertEqual(self.request("follow/uwb", {"enabled": 1})[0], 400)
            self.node.uwb_pub.publish.assert_not_called()
            for enabled in (True, False):
                body = {"enabled": enabled}
                self.assertEqual(self.request("follow/uwb", body), (200, body))
                self.node.uwb_pub.publish.assert_called_with(SimpleNamespace(data=enabled))
                self.assertIs(self.node._uwb_requested, enabled)
        state = {"people": 1, "locked": True, "people_with_depth": 0, "fresh": True, "uwb_active": True,
                 "uwb_ready": True, "local_avoid": True, "depth_fresh": True, "stamp_ns": time.time_ns(), "boxes": []}
        namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
        self.assertIn("UWB", self.node._follow_hint)
        self.assertTrue(self.node._uwb_active and self.node._uwb_ready)
        for source in ("uwb", "depth"):
            state.update(uwb_active=source == "uwb", stamp_ns=time.time_ns(),
                         boxes=[{"locked": True, "meters": 2.23, "range_source": source}])
            namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
            overlay = namespace["follow_overlay"](self.node)
            self.assertEqual(overlay["stamp"], str(state["stamp_ns"]))
            self.assertEqual(overlay["boxes"], state["boxes"])
        state["depth_fresh"] = False
        namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
        self.assertFalse(self.node._follow_avoid)

    def test_follow_status_distinguishes_detection_from_lock(self):
        self.node._lock = threading.Lock()
        self.node._lights = {"person_follow_preview": True}
        state = {"fresh": True, "people": 1, "people_with_depth": 0, "locked": False}
        for changes, hint in [({}, "未获得有效的人体深度"), ({"people_with_depth": 1}, "等待目标锁定"),
                              ({"locked": True}, "已锁定目标"), ({"fresh": False}, "画面延迟过高")]:
            state.update(changes)
            namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
            self.assertEqual(self.node._follow_hint, hint)

    def test_follow_avoidance_needs_live_depth(self):
        self.node._lock = threading.Lock()
        self.node._lights = {"person_follow_preview": True, "person_follow_enabled": True}
        state = {"fresh": True, "depth_fresh": True, "local_avoid": True, "detour": "blocked"}
        namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
        self.assertTrue(self.node._follow_avoid)
        self.assertEqual(self.node._follow_hint, "前方受阻")
        state["depth_fresh"] = False
        namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
        self.assertFalse(self.node._follow_avoid)
        self.assertEqual(self.node._follow_hint, "等待双目深度")

    def test_overlay_expires_even_when_control_acks_continue(self):
        self.node._lock = threading.Lock()
        self.node._lights = {"person_follow_preview": True}
        state = {"fresh": True, "stamp_ns": time.time_ns() - 100000000, "boxes": []}
        namespace["follow_status"](self.node, SimpleNamespace(data=json.dumps(state)))
        self.assertLessEqual(namespace["follow_overlay"](self.node)["ttl_ms"], 150)
        self.node._follow_frame_at -= 0.25
        self.assertIsNone(namespace["follow_overlay"](self.node))

    def test_follow_needs_an_enabled_fresh_preview(self):
        self.node._lock = threading.Lock()
        self.node.shared_control = False
        self.node._lights = {"person_follow_available": False, "person_follow_preview": False}
        self.node.mode_client = Mock()
        self.node.set_mode = lambda mode: namespace["set_mode"](self.node, mode)
        self.assertFalse(self.request("mode", {"mode": "person_follow_preview"})[1]["accepted"])
        self.node._lights["person_follow_available"] = True
        self.assertFalse(self.request("mode", {"mode": "person_follow"})[1]["accepted"])
        self.node._lights["person_follow_preview"] = True
        self.node._follow_overlay = {"stamp": "1", "boxes": []}
        self.node._follow_avoid = True
        self.node._follow_frame_at = time.monotonic() - 2
        self.assertFalse(self.request("mode", {"mode": "person_follow"})[1]["accepted"])
        self.node.mode_client.call_async.assert_not_called()
        self.node._follow_frame_at = time.monotonic()
        self.node._follow_avoid = False
        self.assertFalse(self.request("mode", {"mode": "person_follow"})[1]["accepted"])
        self.node._follow_avoid = True
        future = self.node.mode_client.call_async.return_value
        future.result.return_value = SimpleNamespace(accepted=True, message="ok")
        future.add_done_callback.side_effect = lambda done: done(future)
        with patch.dict(namespace, {"SetMode": SimpleNamespace(Request=SimpleNamespace)}):
            self.assertTrue(self.request("mode", {"mode": "person_follow"})[1]["accepted"])
        self.assertEqual(self.node.mode_client.call_async.call_args.args[0].mode, "person_follow")
        self.assertEqual(self.node._velocity, (0.0, 0.0, 0.0))

    def test_removed_mode_is_rejected_without_calling_controller(self):
        self.node.mode_client = Mock()
        self.node.set_mode = lambda mode: namespace["set_mode"](self.node, mode)
        for mode in ("run", "heart", "right_flip"):
            with self.subTest(mode=mode):
                self.assertEqual(self.request("mode", {"mode": mode}), (400, {"error": "unknown mode"}))
        self.node.mode_client.wait_for_service.assert_not_called()
        self.node.mode_client.call_async.assert_not_called()

    def test_rejected_post_does_not_corrupt_next_request(self):
        for suffix, headers, expected in (
            ("mode", {}, 503),
            ("stop", {"X-Go2-Application": "wrong-client"}, 409),
            ("unknown", {}, 404),
        ):
            with self.subTest(suffix=suffix, headers=headers):
                connection = HTTPConnection(*self.server.server_address, timeout=3)
                try:
                    # Exercise an accepted POST first, on the same connection.
                    self.ready.return_value = True
                    connection.request("POST", "/api/robots/robot-b/stop",
                                       json.dumps({}),
                                       {"X-Go2-Application": "unitree-go2-sdk"})
                    response = connection.getresponse()
                    self.assertEqual(response.status, 200)
                    response.read()
                    self.ready.return_value = False
                    connection.request("POST", "/api/robots/robot-b/" + suffix,
                                       json.dumps({"mode": "terrain"}),
                                       {"X-Go2-Application": "unitree-go2-sdk", **headers})
                    response = connection.getresponse()
                    self.assertEqual(response.status, expected)
                    response.read()
                    connection.request("GET", "/api/robots/robot-b/status")
                    response = connection.getresponse()
                    self.assertEqual(response.status, 200)
                    self.assertEqual(json.loads(response.read()), self.node.status())
                finally:
                    connection.close()

    def test_invalid_body_length_returns_json_error_and_recovers(self):
        for length in ("invalid", "0", "65537"):
            with self.subTest(length=length):
                connection = HTTPConnection(*self.server.server_address, timeout=3)
                try:
                    connection.request("POST", "/api/robots/robot-b/stop", "{}",
                                       {"X-Go2-Application": "unitree-go2-sdk", "Content-Length": length})
                    response = connection.getresponse()
                    self.assertEqual(response.status, 400)
                    self.assertIn("error", json.loads(response.read()))
                    connection.request("GET", "/api/robots/robot-b/status")
                    response = connection.getresponse()
                    self.assertEqual(response.status, 200)
                    response.read()
                finally:
                    connection.close()


if __name__ == "__main__":
    unittest.main()
