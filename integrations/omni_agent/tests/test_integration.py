"""Go2 的独立配置、进程边界与冻结版 Omni Agent 的公开命令。"""

import grp
import json
import os
import subprocess
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest import mock

from go2_runtime import app, config
from go2_runtime.safety.latch import Latch

HERE = Path(__file__).resolve().parents[1]
CONFIG = HERE / "config"


class IntegrationTests(unittest.TestCase):
    def test_external_body_and_voice_configuration(self):
        raw = (CONFIG / "robot.toml").read_text()
        robot = tomllib.loads(raw)
        body = config.load(CONFIG / "body.json")
        self.assertEqual(robot["runtime"], {"socket": body.socket, "group": body.socket_group})
        self.assertNotIn("template", robot)
        self.assertEqual(robot["plugins"]["voice"]["provider"], "voicekit")
        self.assertEqual(robot["plugins"]["voice"]["socket"], "/run/voicekit/voice.sock")
        judge = robot["plugins"]["judge"]
        self.assertEqual(judge["provider"], "intent")
        self.assertEqual(judge["model_id"], "laya-go2-pilot-q-v1")
        self.assertEqual(Path(judge["model_dir"]).name, judge["model_id"])
        self.assertTrue(robot["planner"]["model"]["vision"])
        self.assertEqual(body.camera.backend, "snapshot")
        self.assertIsNone(body.camera.direct)
        self.assertEqual(body.navigation.backend, "pct")
        self.assertGreaterEqual(robot["planner"]["context"]["keep_frames"], len(body.navigation.face_on_arrival))
        tour, notify = robot["planner"]["skills"]
        self.assertIn("look: true", tour["steps"])
        self.assertIn("resume: true", tour["steps"])
        self.assertIn("无法远程发送", notify["steps"])
        for place in body.navigation.face_on_arrival:
            self.assertIn(place, tour["steps"])
        with tempfile.TemporaryDirectory(dir="/tmp") as root:
            # 开发机使用临时路径和本机组，静态检查不启动任何引擎。
            group = grp.getgrgid(os.getegid()).gr_name
            site = Path(root) / "robot.toml"
            for key in (body.socket_group, robot["plugins"]["voice"]["group"]):
                raw = raw.replace(f'group = "{key}"', f'group = "{group}"')
            site.write_text(raw.replace(judge["model_dir"], root).replace("REPLACE_WITH_VISION_MODEL", "test-vlm"))
            proc = subprocess.run(
                [sys.executable, "-m", "omni_agent", "--root", root, "check", "--config", str(site)],
                env=dict(os.environ, LLM_API_KEY="offline-test"), text=True, capture_output=True, timeout=20,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)

    def test_requires_site_identity_and_map_before_ros_start(self):
        raw = json.loads((CONFIG / "body.json").read_text())
        raw["socket_group"] = grp.getgrgid(os.getegid()).gr_name
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(app.importlib, "import_module"):
            raw["state_dir"] = tmp
            problems = app.check(config.parse(raw), test_mode=False)
            self.assertTrue(any("ros_domain_id" in s for s in problems))
            self.assertTrue(any("navigation.map" in s for s in problems))
            raw.update(ros_domain_id=1, go2_robot="demo")
            raw["navigation"]["map"] = "demo"
            self.assertEqual(app.check(config.parse(raw), test_mode=False), [])
            self.assertFalse(list(Path(tmp).iterdir()))

    def test_output_cannot_use_navigation_or_direct_input(self):
        for topic in ("/cmd_vel", "cmd_vel_direct", "/go2/cmd_vel_direct", "/cmd_vel_rc", "/cmd_vel_web"):
            with self.assertRaisesRegex(ValueError, "AI 输入"):
                config.parse({"socket": "body", "topics": {"ai_agent_velocity": topic}})
        with self.assertRaisesRegex(ValueError, "自己转发自己"):
            config.parse({"socket": "body", "navigation": {
                "backend": "pct", "map": "demo", "topics": {"velocity": "cmd_vel_ai"}}})
        with self.assertRaisesRegex(ValueError, "operator_socket"):
            config.parse({"socket": "body", "operator_socket": "./body"})

    def test_second_instance_is_rejected_before_ros_or_latch(self):
        with tempfile.TemporaryDirectory() as tmp:
            with app.instance_lock(tmp):
                with self.assertRaisesRegex(RuntimeError, "运行中"), app.instance_lock(tmp):
                    self.fail("duplicate instance")
            with app.instance_lock(tmp):
                self.assertTrue(Latch(Path(tmp) / "latch.json").latched)

    def test_launcher_never_enables_test_controls(self):
        for args in ([], ["run"], ["run", "config/body.json", "--test-mode"], ["ctl", "reset-latch"]):
            result = subprocess.run([str(HERE / "run.sh"), *args], capture_output=True, timeout=5)
            self.assertEqual(result.returncode, 2, result.stderr)
