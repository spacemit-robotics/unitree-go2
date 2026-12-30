# SPDX-License-Identifier: Apache-2.0
"""Check the Web recording/site boundary without ROS, a camera or an actuator."""

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from go2_mapping import OfflineMap, SiteMaps, write_json


class MappingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.maps = SiteMaps(
            root,
            root / "sdk",
            {
                "models": str(root / "models"),
                "camera": "camera.json",
                "calibration": "2.yaml",
                "body_height": 0.4,
            },
        )
        self.maps.maps.mkdir()
        self.maps.sessions.mkdir()
        self.maps.config.mkdir()
        self.maps.calib.write_text("unit-test")
        self.job = self.maps.sessions / "scan_20260101_010101_abcdef"
        self.job.mkdir()
        self.site = self.maps.maps / self.job.name
        write_json(self.job / "web.json", {"name": "测试", "backend": "offline-pgo"})
        (self.job / "capture").mkdir()
        (self.job / "capture/calibration.yaml").write_text("unit-test")
        write_json(
            self.job / "capture/camera.json",
            {"buffers": {"max_exported_pairs": 5, "decoder_buffer_count": 16}},
        )
        (self.job / "source.mp4").write_bytes(b"test")
        self.task = OfflineMap(self.maps, self.job)
        # The CI runner's temporary filesystem can be smaller than a recording.
        usage = patch("go2_mapping.shutil.disk_usage")
        self.addCleanup(usage.stop)
        self.disk = usage.start().return_value
        self.disk.free = 4 * 1024**3

    def test_low_space_keeps_recording_without_starting_mapper(self):
        self.disk.free = 2 * 1024**3 - 1
        with patch.object(self.maps, "preflight"), patch.object(self.task, "execute") as execute:
            self.task.run()
        execute.assert_not_called()
        self.assertTrue(self.task.done)
        self.assertIn("剩余空间不足", self.task.error)
        self.assertFalse(self.site.exists())
        self.assertEqual((self.job / "source.mp4").read_bytes(), b"test")

    def test_bad_camera_metadata(self):
        for config in ([], {"buffers": None}):
            write_json(self.job / "camera.json", config)
            with self.assertRaises(ValueError):
                self.maps.read_camera(self.job)

    def test_progress_is_per_pass(self):
        self.task.line("SLAM: 199/200 exposures at 30 FPS")
        self.assertIsNone(self.task.count)
        self.task.progress({"acknowledged": 37, "total_targets": 199})
        self.assertEqual(self.task.count, [37, 199])
        self.task.line("CosPlace+ALIKED 32/64 elapsed_s=5")
        self.task.progress({"acknowledged": 199, "total_targets": 199})
        self.assertEqual(self.task.count, [32, 64])
        self.task.line("Depth fusion: 187 aligned poses")
        self.assertIsNone(self.task.count)
        self.task.line("LAS2 warmup: instance=2 iterations=2")
        self.task.progress({"acknowledged": 0, "total_targets": 187})
        self.assertEqual(self.task.count, [3, 8])
        self.task.line("LAS2 ready: input=/camera/full")
        self.task.progress({"acknowledged": 188, "total_targets": 187})
        self.assertIsNone(self.task.count)

    def test_unfinished_site_is_not_selectable(self):
        with patch.object(self.maps, "preflight"), patch.object(self.task, "execute"):
            self.task.run()
        self.assertTrue(self.task.done)
        self.assertFalse(self.site.exists())
        (info,) = self.maps.list()
        self.assertTrue(info["retry"])
        self.assertFalse(info["ready"])
        with self.assertRaises(ValueError):
            self.maps.navigation(self.job.name, False)
        with self.assertRaises(ValueError):
            self.maps.session("../other")

    def test_retry_removes_only_the_current_attempt(self):
        original = self.job / "output_older"
        original.mkdir()
        log = self.job / "build.log"
        for failure in ("cancel", "exit", "invalid"):
            task = OfflineMap(self.maps, self.job)

            def partial(args):
                output = Path(args[args.index("run_offline_pgo_mapping.sh") + 2])
                output.mkdir()
                (output / "camera.json").write_text('{"buffers": {}}')
                (output / "map.bin").write_bytes(b"incomplete")
                log.write_text(failure)
                if failure == "exit":
                    raise RuntimeError("mapper exited")
                if failure == "cancel":
                    task.cancel.set()
                task.ready = True

            with self.subTest(failure=failure), patch.object(self.maps, "preflight"), \
                    patch.object(task, "execute", side_effect=partial), \
                    patch.object(self.maps, "check_output", side_effect=ValueError("invalid output")):
                task.run()
                self.assertTrue(task.done and task.error)
                self.assertFalse(self.site.exists())
                self.assertEqual(list(self.job.glob("output_*")), [original])
                self.assertEqual((self.job / "source.mp4").read_bytes(), b"test")
                self.assertTrue((self.job / "capture/calibration.yaml").exists())
                self.assertEqual(log.read_text(), failure)

    def test_site_transform_and_calibration(self):
        def export(args):
            output = Path(args[args.index("run_offline_pgo_mapping.sh") + 2])
            self.assertFalse(output.exists())
            self.assertFalse(self.site.exists())
            for filename in (
                "visual/map.bin",
                "planning/map.pcd",
                "planning/nav_map.npz",
                "planning/pct.yaml",
                "calibration.yaml",
            ):
                path = output / filename
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("unit-test")
            write_json(
                output / "camera.json",
                {
                    "buffers": {"max_exported_pairs": 16, "decoder_buffer_count": 16},
                    "camera": {"fps": 30},
                },
            )
            write_json(
                output / "map_from_visual_map.json",
                {
                    "mapping": {"traversable_cells": 2, "fused": 20},
                    "map_from_visual_map": [
                        [1, 0, 0, 2],
                        [0, 1, 0, 3],
                        [0, 0, 1, 0],
                        [0, 0, 0, 1],
                    ],
                },
            )
            self.task.line("Navigation site ready: " + str(output))

        cmd = patch.object(self.task, "execute", side_effect=export)
        with patch.object(self.maps, "preflight"), cmd:
            self.task.run()
        self.assertFalse(self.task.error)
        (info,) = self.maps.list()
        self.assertTrue(info["ready"])
        self.assertEqual(self.maps.cloud(info["key"]), self.site / "planning/map.pcd")
        args = self.maps.navigation(info["key"], False)
        self.assertIn(f"site_directory:={self.site}", args)
        self.assertNotIn("visual_map_is_planning_map:=true", args)
        self.assertIn("cmd_vel_topic:=/go2/web_nav/velocity", args)
        config = json.loads((self.site / "camera.json").read_text())
        self.assertEqual(config["buffers"]["max_exported_pairs"], 5)
        self.assertEqual(config["camera"]["fps"], 30)
        self.maps.calib.write_text("different")
        self.assertFalse(self.maps.inspect(info["key"])["ready"])
        self.maps.calib.write_text("unit-test")
        config["buffers"]["max_exported_pairs"] = 16
        write_json(self.site / "camera.json", config)
        self.assertFalse(self.maps.inspect(info["key"])["ready"])


if __name__ == "__main__":
    unittest.main()
