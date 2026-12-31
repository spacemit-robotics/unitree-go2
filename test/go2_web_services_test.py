# SPDX-License-Identifier: Apache-2.0
"""Exercise the page 6 service lifecycle without ROS nodes, systemd or hardware."""

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
CONFIG = [
    json.dumps({"sdk": "/sdk", "root": "/maps"}),
    json.dumps(
        {
            "robot_id": "go2",
            "operator_socket": "/test.sock",
            "state_dir": "/test",
            "navigation": {"backend": "pct", "map": "office"},
        }
    ),
]
with patch.dict(os.environ, GO2_SITE_CONFIG="test.json"), patch.object(
    Path, "read_text", side_effect=CONFIG
):
    import go2_web_services as web


class AgentServiceTest(unittest.TestCase):
    def test_selected_components(self):
        target = (
            "Id=go2-agent.target\nActiveState=active\nWants=go2-agent-planner.service"
        )
        units = "\n\n".join(
            f"Id=go2-agent-{k}.service\nActiveState=active"
            for k in ("body", "core", "voice", "judge")
        )
        with patch.object(web.sp, "run") as run:
            run.return_value.stdout = target + "\n\n" + units
            self.assertEqual(web.agent_service(), "degraded")
            run.return_value.stdout += (
                "\n\nId=go2-agent-planner.service\nActiveState=active"
            )
            self.assertEqual(web.agent_service(), "active")
            run.return_value.stdout = (
                "Id=go2-agent.target\nActiveState=inactive\n\n" + units
            )
            self.assertEqual(web.agent_service(), "transition")
            run.side_effect = web.sp.TimeoutExpired("systemctl", 4)
            self.assertEqual(web.agent_service(), "unknown")


class LifecycleTest(unittest.TestCase):
    def fake(self, obj, name, **kwargs):
        p = patch.object(obj, name, **kwargs)
        self.addCleanup(p.stop)
        return p.start()

    def setUp(self):
        self.state = {
            "robot_id": "go2",
            "boot": "first",
            "ready": True,
            "owned": False,
            "stopped": True,
            "active_actions": [],
        }
        self.fake(web, "bindings", return_value={})
        self.service = self.fake(web, "agent_service", return_value="active")
        self.table = {"file": "/test/places.json", "map": "office"}
        self.operator = self.fake(
            web,
            "operator",
            side_effect=lambda cmd: self.table if cmd == "place.list" else self.state,
        )
        self.fake(Path, "exists", return_value=True)
        self.fake(Path, "is_char_device", return_value=True)
        self.fake(web.sp, "run", return_value=Mock(returncode=1))
        self.fake(web, "guard", return_value={"camera": {"enabled": False}})
        self.fake(web, "active", return_value=False)
        self.fake(web, "load_cloud")
        self.launch = self.fake(web, "launch")
        self.launch.return_value.poll.return_value = None
        self.bridge = self.fake(web, "bridge", create=True)
        self.bridge.armed = False
        self.bridge.track_time = web.now()
        self.bridge.tracking_mode = "VIO"
        self.bridge.report = {"state": "idle"}
        maps = self.fake(web, "maps")
        maps.list.return_value = [{"key": "office", "map_id": "office", "ready": True}]
        maps.inspect.return_value = {"map_id": "office"}
        maps.camera.read_text.return_value = '{"camera":{"device":"/dev/test"}}'
        self.svc = web.Services()
        self.svc.site = "office"
        self.cmd = self.fake(self.svc, "agent_cmd")
        self.client = {"site": "office", "agent_boot": "first", "from_mode": "agent"}

    def test_stale_selection_and_live_table(self):
        with self.assertRaises(ValueError):
            self.svc.action("both", dict(self.client, site="wrong"))
        for changed in ({"map": "other"}, {"file": "/wrong"}, {"problem": "broken"}):
            with patch.dict(self.table, changed), self.assertRaises(ValueError):
                self.svc.action("both", self.client)
        self.launch.assert_not_called()
        self.cmd.assert_not_called()

    def test_discovery_and_stop(self):
        self.svc.sync_agent()
        self.assertEqual(self.svc.mode, "agent")
        self.cmd.assert_not_called()
        self.svc.action("stop", self.client)
        self.cmd.assert_called_once_with("stop")
        self.assertEqual(self.svc.mode, "off")

    def test_duplicate_import_after_selection(self):
        web.maps.list.return_value.append({"key": "copy", "map_id": "office", "ready": True})
        with self.assertRaisesRegex(ValueError, "地图标识重复"):
            self.svc.action("both", self.client)
        self.launch.assert_not_called()
        self.cmd.assert_not_called()

    def test_switches_change_visual_processes_only(self):
        self.svc.action("both", self.client)
        self.assertEqual(self.svc.mode, "both")
        self.assertEqual(
            [c.args[0] for c in self.launch.call_args_list], ["both", "snapshot"]
        )
        self.client["from_mode"] = "both"
        self.bridge.report["state"] = "planning"
        with self.assertRaises(ValueError):
            self.svc.action("agent", self.client)
        self.assertEqual(self.svc.mode, "both")
        self.bridge.report["state"] = "completed"
        self.svc.action("agent", self.client)
        self.assertIsNone(self.svc.camera)
        self.assertIsNone(self.svc.snapshot)
        self.assertEqual(self.svc.mode, "agent")
        self.cmd.assert_not_called()
        self.assertTrue(
            all(
                c in (call("status"), call("place.list"))
                for c in self.operator.call_args_list
            )
        )

    def test_visual_failure_preserves_running_agent(self):
        self.launch.side_effect = OSError("camera")
        with self.assertRaises(OSError):
            self.svc.action("both", self.client)
        self.assertEqual(self.svc.mode, "agent")
        self.cmd.assert_not_called()

    def test_cold_start_rolls_back_only_new_session(self):
        self.service.side_effect = ["inactive", "active", "inactive"]
        self.launch.side_effect = OSError("camera")
        with self.assertRaises(OSError):
            self.svc.action("both", {"site": "office"})
        self.assertEqual(self.cmd.call_args_list, [call("start"), call("stop")])
        self.assertEqual(self.svc.mode, "off")

    def test_start_race_never_stops_other_agent(self):
        self.service.return_value = "inactive"
        self.cmd.side_effect = ValueError("already running")
        with self.assertRaises(ValueError):
            self.svc.action("agent", {})
        self.cmd.assert_called_once_with("start")

    def test_no_stale_commands(self):
        self.svc.action("both", self.client)
        with self.assertRaises(ValueError):
            self.svc.action("stop", self.client)
        self.state["boot"] = "replacement"
        with self.assertRaises(ValueError):
            self.svc.action("stop", dict(self.client, from_mode="both"))
        self.assertEqual(self.svc.mode, "agent")
        self.assertIsNone(self.svc.camera)
        self.cmd.assert_not_called()

    def test_handover_and_active_actions(self):
        self.state["owned"] = True
        with self.assertRaises(ValueError):
            self.svc.action("stop", self.client)
        self.state.update(owned=False, active_actions=["navigate"])
        for action in ("stop", "both", "nav"):
            with self.assertRaises(ValueError):
                self.svc.action(action, self.client)
        self.cmd.assert_not_called()
        self.launch.assert_not_called()

    def test_status_loss_and_external_stop(self):
        self.svc.action("both", self.client)
        self.operator.side_effect = OSError("socket")
        self.svc.sync_agent()
        self.assertEqual(self.svc.agent_service, "degraded")
        self.assertEqual(self.svc.mode, "both")
        self.service.return_value = "inactive"
        self.svc.sync_agent()
        self.assertEqual(self.svc.mode, "off")
        self.assertIsNone(self.svc.camera)
        self.cmd.assert_not_called()


class SiteSelectionTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.legacy = self.root / "places.json"
        self.office = {
            "map": "office-id",
            "places": [{"name": "A", "x": 1, "y": 2, "yaw": 0}],
        }
        self.legacy.write_text(json.dumps(self.office))
        self.config = self.root / "body.json"
        self.body = {
            "state_dir": str(self.root),
            "navigation": {
                "backend": "pct",
                "map": "office-id",
                "face_on_arrival": ["A"],
            },
            "robot_id": "go2",
        }
        self.config.write_text(json.dumps(self.body))
        self.config.chmod(0o640)
        self.maps = Mock()
        self.maps.site.side_effect = lambda key: self.root / key
        self.maps.list.return_value = [
            {"map_id": "office-id", "key": "old", "ready": True},
            {"map_id": "new-id", "key": "new", "ready": True, "status": "可导航"},
        ]
        self.maps.inspect.side_effect = lambda key: next(
            m for m in self.maps.list() if m["key"] == key
        )
        self.service = Mock(return_value="inactive")
        p = patch.multiple(
            web,
            BODY_FILE=self.config,
            body=self.body,
            maps=self.maps,
            cfg={"default": "old"},
            guard=Mock(),
            active=Mock(return_value=False),
            agent_service=self.service,
            load_cloud=Mock(side_effect=lambda key: key),
        )
        self.addCleanup(p.stop)
        p.start()
        self.svc = web.Services()

    def select(self, key):
        return self.svc.action("select", {"key": key})

    def test_switch_and_restore(self):
        self.assertEqual(self.svc.places(), self.office["places"])
        self.assertIn("暂无地点", self.select("new"))
        nav = json.loads(self.config.read_text())["navigation"]
        self.assertEqual(nav["map"], "new-id")
        self.assertEqual(nav["face_on_arrival"], ["A"])
        self.assertEqual(self.config.stat().st_mode & 0o777, 0o640)
        path = Path(nav["places_file"])
        self.assertEqual(json.loads(path.read_text()), {"map": "new-id", "places": []})
        self.assertEqual(web.Services().site, "new")
        point = {"name": "A", "x": 23, "y": 12, "yaw": 1}
        path.write_text(json.dumps({"map": "new-id", "places": [point]}))
        self.assertEqual(self.svc.places(), [point])
        self.select("old")
        self.assertEqual(self.svc.places(), self.office["places"])
        self.assertEqual(json.loads(self.legacy.read_text()), self.office)
        self.select("new")
        self.assertEqual(self.svc.places(), [point])
        self.maps.list.return_value.pop()
        self.assertIsNone(web.Services().site)

    def test_custom_legacy_path_and_preview(self):
        path = self.root / "custom.json"
        self.legacy.rename(path)
        self.body["navigation"]["places_file"] = str(path)
        self.config.write_text(json.dumps(self.body))
        self.svc.action("preview", {"key": "new"})
        self.assertEqual(self.svc.site, "old")
        self.assertEqual(self.svc.places(), [])
        self.assertEqual(web.bindings(), {})
        self.select("new")
        self.select("old")
        self.assertEqual(web.places_path(self.body["navigation"]), path)
        self.assertEqual(self.svc.places(), self.office["places"])

    def test_imports_with_the_same_source(self):
        from go2_mapping import file_hash

        cfg = {"calibration": "camera.yaml", "sites": {}, "default": "old"}
        maps = web.SiteMaps(self.root, self.root, cfg)
        maps.config.mkdir()
        maps.calib.write_text("calibration")
        before = self.config.read_bytes()
        places = self.legacy.read_bytes()
        with patch.object(web, "maps", maps):
            for key in ("old", "copy"):
                cfg["sites"][key] = {"id": "office-id", "aligned": True}
                site = maps.maps / key
                for name in ("visual/map.bin", "planning/nav_map.npz", "display/cloud.pcd"):
                    (site / name).parent.mkdir(parents=True)
                    (site / name).write_text(key)
                manifest = {"source": "office-id", "calibration_sha256": file_hash(maps.calib)}
                (site / "visual/manifest.json").write_text(json.dumps(manifest))
                self.assertTrue(maps.inspect(key)["ready"])
                if key == "old":
                    self.select(key)
            with self.assertRaisesRegex(ValueError, "地图标识重复"):
                self.select("copy")
            self.svc.active_sites = maps.list()
            self.assertEqual(self.svc.places(), [])
            self.assertIsNone(web.Services().site)
            (maps.maps / "old").rename(self.root / "archived")
            with self.assertRaisesRegex(ValueError, "已关联其他目录"):
                self.select("copy")
        self.assertEqual(self.svc.site, "old")
        self.assertEqual(web.bindings()["office-id"]["key"], "old")
        self.assertEqual(self.config.read_bytes(), before)
        self.assertEqual(self.legacy.read_bytes(), places)

    def test_broken_legacy_only_blocks_its_own_map(self):
        self.legacy.write_text("{")
        self.assertIn("旧地点表", self.select("new"))
        path = web.places_path(self.body["navigation"])
        self.assertEqual(json.loads(path.read_text()), {"map": "new-id", "places": []})
        with self.assertRaises(ValueError):
            self.select("old")
        self.assertEqual(self.svc.site, "new")
        self.assertEqual(self.legacy.read_text(), "{")
        self.assertEqual(web.places_path(self.body["navigation"]), path)

    def test_wrong_table_never_overwritten(self):
        self.select("new")
        self.legacy.write_text('{"map":"unrelated","places":[]}')
        before = self.config.read_bytes()
        with self.assertRaises(ValueError):
            self.select("old")
        self.assertEqual(self.config.read_bytes(), before)
        self.assertEqual(self.svc.site, "new")
        self.assertEqual(self.svc.picture, "new")
        self.assertEqual(json.loads(self.legacy.read_text())["map"], "unrelated")

    def test_busy_and_changed_config(self):
        self.service.return_value = "transition"
        with self.assertRaises(ValueError):
            self.select("new")
        self.service.return_value = "inactive"
        self.config.write_text("{}")
        with self.assertRaises(ValueError):
            self.select("new")
        self.assertEqual(self.config.read_text(), "{}")
        self.assertEqual(self.svc.site, "old")

    def test_failed_config_write(self):
        self.select("old")
        replace = os.replace

        def fail(src, dst):
            if dst == self.config:
                raise OSError("disk full")
            replace(src, dst)

        with patch.object(os, "replace", side_effect=fail), self.assertRaises(OSError):
            self.select("new")
        self.assertEqual(self.svc.site, "old")
        self.assertEqual(web.Services().site, "old")
        self.assertEqual(self.svc.places(), self.office["places"])

    def test_none_keeps_standalone_navigation(self):
        self.body["navigation"] = {"backend": "none"}
        self.config.write_text(json.dumps(self.body))
        before = self.config.read_bytes()
        self.assertIn("仅独立导航", self.select("new"))
        self.assertEqual(self.config.read_bytes(), before)
        self.assertEqual(self.svc.site, "new")
        self.assertEqual(self.svc.places(), [])


if __name__ == "__main__":
    unittest.main()
