"""Validate the optional SDK entry point without systemd, downloads or a physical body."""
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import tempfile
import tomllib
import unittest
from unittest import mock

HERE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("go2_agent", HERE / "go2_agent.py")
app = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(app)


class DeliveryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.prefix = Path(self.tmp.name)
        patch = mock.patch.object(app, "PREFIX", self.prefix)
        patch.start()
        self.addCleanup(patch.stop)
        for key, path in (("QWEN_CFG", self.prefix / "go2-qwen3-asr.json"),
                          ("QWEN_SERVER", self.prefix / "spacemit-asr-qwen3")):
            patch = mock.patch.object(app, key, path)
            patch.start()
            self.addCleanup(patch.stop)
        path = self.prefix / app.SHARE / "config/robot.toml"
        path.parent.mkdir(parents=True)
        path.write_bytes((HERE / "config/robot.toml").read_bytes())
        self.site = tomllib.loads(path.read_text())
        self.full = self.site.pop("planner")
        self.voice = {"audio": {"wake": "kws"}, "users": {"omni-agent": "controller"},
                      "runtime": "/run/voicekit", "group": "voicekit"}
        self.body = app.body_config(HERE / "config/body.json", self.prefix / "absent", True)

    def test_local_profile_and_pinned_model(self):
        self.assertEqual(self.body["navigation"], {"backend": "none"})
        self.assertEqual(self.body["camera"], {"backend": "none"})
        self.assertIsNone(self.body["ros_domain_id"])
        judge = app.validate(self.site, self.voice, self.body)
        self.assertEqual(judge["model_id"], "laya-go2-pilot-q-v1")
        judge["model_id"] = "laya-multilingual-v1"
        with self.assertRaisesRegex(ValueError, "pinned"):
            app.validate(self.site, self.voice, self.body)

    def test_las2_offline_requires_verified_local_file(self):
        script = self.prefix / "download_navigation_models.sh"
        script.touch()
        directory = self.prefix / "models/vision"
        model = directory / "LAS2_M_288x384.fp16.onnx"
        with mock.patch.object(app, "run") as run:
            with self.assertRaisesRegex(ValueError, "Missing offline LAS2"):
                app.prepare_las2(script, directory, offline=True)
            run.assert_not_called()
            directory.mkdir(parents=True)
            model.write_bytes(b"wrong")
            run.side_effect = subprocess.CalledProcessError(1, "verify")
            with self.assertRaises(subprocess.CalledProcessError):
                app.prepare_las2(script, directory, offline=True)
            self.assertEqual(run.call_count, 1)
            self.assertEqual(model.read_bytes(), b"wrong")
            self.assertEqual(list(directory.iterdir()), [model])

    def test_las2_uses_one_shared_verified_copy_and_keeps_failed_download_private(self):
        script = self.prefix / "download_navigation_models.sh"
        script.touch()
        directory = self.prefix / "models/vision"
        directory.mkdir(parents=True)
        model = directory / "LAS2_M_288x384.fp16.onnx"
        model.write_bytes(b"old")

        def verify(*args, env):
            self.assertEqual(args, ("bash", script, "--las2-only"))
            cache = Path(env["HOME"]) / ".cache/models/vision" / model.name
            if cache.exists():
                self.assertTrue(cache.samefile(model))
                if cache.read_bytes() == b"ok":
                    return
                raise subprocess.CalledProcessError(1, "verify")
            cache.write_bytes(data)
            if data != b"ok":
                raise subprocess.CalledProcessError(1, "download")

        with mock.patch.object(app, "run", side_effect=verify):
            data = b"partial"
            with self.assertRaises(subprocess.CalledProcessError):
                app.prepare_las2(script, directory, offline=False)
            self.assertEqual(model.read_bytes(), b"old")
            data = b"ok"
            app.prepare_las2(script, directory, offline=False)
            app.prepare_las2(script, directory, offline=True)
            self.assertEqual(model.read_bytes(), b"ok")
            self.assertEqual(list(directory.iterdir()), [model])

    def test_offline_http_dependency_is_pinned(self):
        data = b"verified wheel"
        with mock.patch.object(app, "H11_SHA256", hashlib.sha256(data).hexdigest()), \
                mock.patch.object(app, "urlopen", side_effect=[io.BytesIO(b"bad"), io.BytesIO(data)]) as fetch:
            with self.assertRaisesRegex(ValueError, "Missing or invalid"):
                app.http_dependency(self.prefix)
            fetch.assert_not_called()
            with self.assertRaisesRegex(ValueError, "SHA256"):
                app.http_dependency(self.prefix, download=True)
            path = app.http_dependency(self.prefix, download=True)
            self.assertEqual(path.read_bytes(), data)
            self.assertEqual(app.http_dependency(self.prefix), path)
            path.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "Missing or invalid"):
                app.http_dependency(self.prefix)
            self.assertEqual(fetch.call_count, 2)

    def test_go2_voice_defaults_and_pinned_sound(self):
        # Use a separate install root to catch stale staging paths in the device profile.
        stage = self.prefix / "staging"
        template = stage / "share/voicekit/robot.json"
        template.parent.mkdir(parents=True)
        self.voice["audio"]["kws"] = {"model_dir": "xiaojin-v1", "threads": 1}
        self.voice["api"] = {}
        self.voice["audio"].update(asr={"model": "sensevoice"}, tts={"model": "matcha_zh_en"})
        template.write_text(json.dumps(self.voice))
        data = b"verified clip"
        with mock.patch.object(app, "ACK_SHA256", hashlib.sha256(data).hexdigest()), \
                mock.patch.object(app, "urlopen", side_effect=[io.BytesIO(b"bad"), io.BytesIO(data)]) as fetch:
            with self.assertRaisesRegex(ValueError, "Missing or invalid wake sound"):
                app.voice_config(stage)
            fetch.assert_not_called()
            with self.assertRaisesRegex(ValueError, "SHA256"):
                app.wake_ack(stage, download=True)
            clip = app.wake_ack(stage, download=True)
            voice = app.voice_config(stage)
            qwen = app.voice_config(stage, qwen=True)
            self.assertEqual(qwen["audio"]["asr"], {"model": "qwen3-asr", "endpoint": app.QWEN_ENDPOINT})
            self.assertEqual(qwen["audio"]["tts"], voice["audio"]["tts"])
            self.assertEqual(qwen["audio"]["wake_ack"], voice["audio"]["wake_ack"])
            self.assertEqual(json.loads(template.read_text()), self.voice)
            self.assertEqual(voice["audio"]["kws"], {
                "model_dir": "/var/lib/voicekit/.cache/models/kws/xiaojin-ft06j-s3e9-t070", "threads": 1})
            self.assertEqual(voice["api"]["python"], str(app.PYTHON))
            for module in ("asr", "tts"):
                self.assertEqual(voice["audio"][module]["a100_cores"], [4, 5])
                self.assertEqual(voice["audio"][module]["threads"], 2)
            installed = self.prefix / app.SHARE / "audio/006_im_here.wav"
            self.assertEqual(voice["audio"]["wake_ack"], {"file": str(installed), "gain_db": -18})
            installed.parent.mkdir(parents=True)
            installed.write_bytes(clip.read_bytes())
            app.validate(self.site, voice, self.body)
            installed.write_bytes(b"damaged")
            with self.assertRaisesRegex(ValueError, "Missing or invalid wake sound"):
                app.validate(self.site, voice, self.body)
            # Custom sounds are checked by VoiceKit, not pinned by the application.
            voice["audio"]["wake_ack"]["file"] = "/opt/site/own.wav"
            app.validate(self.site, voice, self.body)
            self.assertEqual(fetch.call_count, 2)

    def test_keep_existing_voice_profile(self):
        current = self.prefix / "voicekit.json"
        current.write_bytes(b"site settings")
        app.write_once(current, "replacement", app.VOICE)
        self.assertEqual(current.read_bytes(), b"site settings")

    def test_qwen_endpoint_alone_does_not_claim_an_external_server(self):
        self.voice["audio"]["asr"] = {"model": "qwen3-asr", "endpoint": app.QWEN_ENDPOINT}
        app.validate(self.site, self.voice, self.body)
        files = app.unit_files(self.site, self.body)
        self.assertNotIn(app.service("asr"), files)
        self.assertNotIn(app.service("asr"), files[app.service("voice")])
        app.QWEN_CFG.write_text("{}")
        with self.assertRaisesRegex(ValueError, "launcher"):
            app.validate(self.site, self.voice, self.body)
        app.QWEN_SERVER.touch(mode=0o755)
        app.validate(self.site, self.voice, self.body)
        self.voice["audio"]["asr"]["endpoint"] = "http://elsewhere:8063/v1/chat/completions"
        with self.assertRaisesRegex(ValueError, "Local ASR requires"):
            app.validate(self.site, self.voice, self.body)

    def test_local_asr_preparation_is_separate_from_voicekit(self):
        body, voice = self.prefix / "body.json", self.prefix / "voice.json"
        body.write_text(json.dumps(self.body))
        self.voice["audio"]["asr"] = {"model": "qwen3-asr", "endpoint": app.QWEN_ENDPOINT}
        voice.write_text(json.dumps(self.voice))
        app.QWEN_CFG.write_text('{"model":"qwen3-asr","a100_cores":[4,5]}')
        app.QWEN_SERVER.touch(mode=0o755)
        with mock.patch.object(app, "BODY_CFG", body), mock.patch.object(app, "VOICE_CFG", voice), \
                mock.patch.object(app, "check_ep"), mock.patch.object(app, "as_user") as invoke, \
                mock.patch.object(app, "run"):
            for prepare in (False, True):
                invoke.reset_mock()
                app.check(self.site, prepare_audio=prepare)
                expected = "--prepare" if prepare else "--check"
                invoke.assert_any_call(app.VOICE, app.QWEN_SERVER, "--config", app.QWEN_CFG, expected)
                self.assertEqual(sum(app.QWEN_SERVER in c.args for c in invoke.call_args_list), 1)
            app.QWEN_CFG.unlink()
            invoke.reset_mock()
            app.check(self.site, prepare_audio=True)
            self.assertFalse(any(app.QWEN_SERVER in c.args for c in invoke.call_args_list))

    def test_local_server_waits_for_preflight_and_controls_readiness(self):
        app.QWEN_CFG.touch()
        files = app.unit_files(self.site, self.body)
        name = app.service("asr")
        unit = files[name]
        for directive in ("User=voicekit", "Type=notify", "Restart=on-failure", "CPUAffinity=6 7",
                          "After=" + app.PREFLIGHT, f"ExecStart=:{app.QWEN_SERVER} --config {app.QWEN_CFG}"):
            self.assertIn(directive + "\n", unit)
        self.assertNotIn("EnvironmentFile=", unit)
        self.assertNotIn("EP_INTRA_THREAD_AFFINITY", unit)
        self.assertIn(name, files[app.TARGET])
        for part in ("core", "voice"):
            for key in ("Requires=", "After="):
                line = next(line for line in files[app.service(part)].splitlines() if line.startswith(key))
                self.assertIn(name, line)
        with mock.patch.object(app, "SYSTEMD", self.prefix), mock.patch.object(app, "run"):
            app.publish(files)
            app.QWEN_CFG.unlink()
            with self.assertRaisesRegex(ValueError, "Stale"):
                app.require_current(self.site, self.body)
            app.publish(app.unit_files(self.site, self.body))
            self.assertFalse((self.prefix / name).exists())
            (self.prefix / name).write_text("external unit")
            with self.assertRaisesRegex(ValueError, "Refusing"):
                app.publish(files)
            self.assertEqual((self.prefix / name).read_text(), "external unit")

    def test_controller_and_placeholder_required(self):
        self.voice["users"]["omni-agent"] = "observer"
        with self.assertRaisesRegex(ValueError, "controller"):
            app.validate(self.site, self.voice, self.body)
        self.voice["users"]["omni-agent"] = "controller"
        self.site["planner"] = self.full
        with self.assertRaisesRegex(ValueError, "planner.model.model"):
            app.validate(self.site, self.voice, self.body)

    def test_only_planner_gets_key_only_core_gets_both_groups(self):
        self.assertNotIn("planner", [part[0] for part in app.units(self.site)])
        self.site["planner"] = self.full
        for name, user, command, properties, _ in app.units(self.site):
            self.assertNotIn("unlock", command)
            self.assertNotIn("arm", command)
            self.assertNotIn("--test-mode", command)
            self.assertNotIn("go2_node", command)
            self.assertEqual("EnvironmentFile=" in str(properties), name == "planner")
            self.assertEqual("Environment=HOME=/var/lib/voicekit" in properties, name == "voice")
            self.assertEqual(f"SupplementaryGroups={app.VOICE} {app.BODY}" in properties, name == "core")

    def test_video_group_only_when_direct_camera_is_enabled(self):
        for direct in (True, False):
            for name, _, _, properties, _ in app.units(self.site, direct_camera=direct):
                self.assertEqual("SupplementaryGroups=video" in properties, direct and name == "body")

    def test_snapshot_probe_is_explicit_and_uses_the_body_account(self):
        camera = {"backend": "snapshot", "service": "/front"}
        self.body["camera"] = camera
        body, voice = self.prefix / "body.json", self.prefix / "voice.json"
        body.write_text(json.dumps(self.body))
        voice.write_text(json.dumps(self.voice))
        target = self.prefix / "lib/unitree_go2/left_snapshot"
        target.parent.mkdir(parents=True)
        with mock.patch.object(app, "BODY_CFG", body), \
                mock.patch.object(app, "VOICE_CFG", voice), \
                mock.patch.object(app, "check_ep"), mock.patch.object(app, "as_user") as invoke, \
                mock.patch.object(app, "run"):
            with self.assertRaisesRegex(ValueError, "Missing snapshot node"):
                app.check(self.site)
            target.touch(mode=0o755)
            app.check(self.site)
            command = mock.call(app.BODY, *app.body_command("probe-camera"))
            self.assertNotIn(command, invoke.call_args_list)
            app.check(self.site, probe_camera=True)
            self.assertIn(command, invoke.call_args_list)
            self.body["camera"] = {"backend": "none"}
            body.write_text(json.dumps(self.body))
            with self.assertRaisesRegex(ValueError, "camera.backend"):
                app.check(self.site, probe_camera=True)

    def test_application_supplies_the_motion_exclusion_words(self):
        beyond = self.site["core"]["fast"]["beyond"]
        for word in ("跳", "舞", "空翻", "跟头", "筋斗", "翻滚", "打滚", "倒立",
                     "直立", "比心", "比个心", "握手", "作揖"):
            self.assertIn(word, beyond)

    def test_ep_floor_rejects_missing_and_legacy_packages(self):
        for status, version, ok in (("not-installed", "", False), ("installed", "2.0.7+2", False),
                                    ("installed", "2.0.8+20261215", True)):
            with self.subTest(version=version), mock.patch.object(app.subprocess, "run") as run:
                run.side_effect = [mock.Mock(returncode=0, stdout=f"{status} {version}"),
                                   mock.Mock(returncode=0 if ok else 1)]
                if ok:
                    app.check_ep()
                else:
                    with self.assertRaisesRegex(ValueError, "spacemit-onnxruntime"):
                        app.check_ep()
                if version:
                    run.assert_called_with(["dpkg", "--compare-versions", version, "ge", "2.0.8"])

    def test_service_profile_has_bounded_restarts_and_isolated_resources(self):
        self.site["planner"] = self.full
        files = app.unit_files(self.site, self.body)
        self.assertEqual(len(files), 7)
        for name in app.NAMES:
            if name == "asr":
                self.assertNotIn(app.service(name), files)
                continue
            unit = files[app.service(name)]
            self.assertIn(f"PartOf={app.TARGET}\n", unit)
            self.assertIn(f"Requires={app.PREFLIGHT}\n", unit)
            self.assertIn("CPUAffinity=6 7\n", unit)
            self.assertIn("Restart=on-failure\n", unit)
            self.assertIn("StartLimitBurst=5\n", unit)
            self.assertIn(app.service(name), files[app.TARGET])
            self.assertEqual("EnvironmentFile=" in unit, name == "planner")
            self.assertEqual("LimitRTPRIO=5\n" in unit, name == "voice")
            self.assertEqual("AEC_CAPTURE_RT_PRIO=5" in unit, name == "voice")
            self.assertEqual("EP_INTRA_THREAD_AFFINITY=12;13" in unit, name == "voice")
            self.assertEqual("EP_INTRA_THREAD_AFFINITY=14;15" in unit, name == "judge")
            self.assertNotIn("LD_LIBRARY_PATH", unit)
            self.assertNotIn("go2_node", unit)
            self.assertNotIn("unlock", unit)
        self.assertIn("WantedBy=multi-user.target", files[app.TARGET])
        self.assertIn("/bin/go2-agent preflight", files[app.PREFLIGHT])
        self.assertIn('source "$1/local_setup.bash"', files[app.service("body")])

    def test_enable_does_not_start_and_preserves_external_units(self):
        with mock.patch.object(app, "SYSTEMD", self.prefix), \
                mock.patch.object(app, "active", return_value=False), \
                mock.patch.object(app, "check", return_value=self.body) as check, \
                mock.patch.object(app, "run") as run, mock.patch.object(Path, "is_dir", return_value=True):
            app.start(self.site, enable=True)
            check.assert_called_once_with(self.site, prepare_audio=True)
            self.assertEqual(run.call_args_list, [mock.call("systemctl", "daemon-reload"),
                                                  mock.call("systemctl", "enable", app.TARGET)])
            self.assertFalse((self.prefix / app.service("planner")).exists())
            app.require_current(self.site, self.body)
            self.site["planner"] = self.full
            with self.assertRaisesRegex(ValueError, "Stale"):
                app.require_current(self.site, self.body)
            external = self.prefix / app.service("body")
            external.write_text("site unit")
            with self.assertRaisesRegex(ValueError, "Refusing"):
                app.start(self.site, enable=True)
            self.assertEqual(external.read_text(), "site unit")

    def test_systemd_preflight_command_runs_checks_and_prepares_directories(self):
        with mock.patch.object(app.sys, "argv", ["go2-agent", "preflight"]), \
                mock.patch.object(app, "BODY_CFG", self.prefix / "body.json"), \
                mock.patch.object(app.os, "geteuid", return_value=0), \
                mock.patch.object(app, "toml", return_value=self.site), \
                mock.patch.object(app, "active", return_value=False), \
                mock.patch.object(app, "check", return_value=self.body) as check, \
                mock.patch.object(app, "require_current") as current, \
                mock.patch.object(app.os.path, "lexists", return_value=False), \
                mock.patch.object(app, "run") as run:
            app.main()
            check.assert_called_once_with(self.site, prepare_audio=True)
            current.assert_called_once_with(self.site, self.body)
            self.assertEqual([call.args[0] for call in run.call_args_list], ["install", "systemd-tmpfiles"])

    def test_enable_live_does_not_reload_models_or_start_a_second_service(self):
        body, voice = self.prefix / "body.json", self.prefix / "voice.json"
        body.write_text(json.dumps(self.body))
        voice.write_text(json.dumps(self.voice))
        with mock.patch.object(app, "active", side_effect=lambda unit: unit not in app.STANDALONE), \
                mock.patch.object(app, "BODY_CFG", body), mock.patch.object(app, "VOICE_CFG", voice), \
                mock.patch.object(app, "check_ep"), mock.patch.object(app, "check") as check, \
                mock.patch.object(app, "require_current"), mock.patch.object(app, "run") as run, \
                mock.patch.object(Path, "is_dir", return_value=True):
            with self.assertRaisesRegex(ValueError, "Already running"):
                app.start(self.site)
            app.start(self.site, enable=True)
            check.assert_not_called()
            run.assert_called_once_with("systemctl", "enable", app.TARGET)

    def test_preflight_conflicts_or_failed_checks_prevent_boot(self):
        with mock.patch.object(app, "active", side_effect=lambda unit: unit == "voicekit.service"), \
                mock.patch.object(app, "run") as run, mock.patch.object(app, "check") as check:
            with self.assertRaisesRegex(ValueError, "voicekit.service"):
                app.preflight(self.site)
            check.assert_not_called()
            run.assert_not_called()
        with mock.patch.object(app, "active", return_value=False), \
                mock.patch.object(app, "check", side_effect=ValueError("bad config")), \
                mock.patch.object(app, "run") as run:
            with self.assertRaisesRegex(ValueError, "bad config"):
                app.preflight(self.site)
            run.assert_not_called()

    def test_failed_start_rolls_back_own_units_only(self):
        body, voice = self.prefix / "body.json", self.prefix / "voice.json"
        body.write_text(json.dumps(self.body))
        voice.write_text(json.dumps(self.voice))
        with mock.patch.object(app, "active", return_value=False), \
                mock.patch.object(app, "BODY_CFG", body), mock.patch.object(app, "VOICE_CFG", voice), \
                mock.patch.object(app, "check_ep"), mock.patch.object(app, "publish"), \
                mock.patch.object(app, "run", side_effect=OSError("no device")) as run, \
                mock.patch.object(Path, "is_dir", return_value=True), \
                mock.patch.object(app.subprocess, "run") as rollback:
            with self.assertRaisesRegex(OSError, "no device"):
                app.start(self.site)
            run.assert_called_once_with("systemctl", "start", app.TARGET)
            rollback.assert_called_once_with(["systemctl", "stop", app.TARGET])

    def test_site_files_are_not_overwritten(self):
        path = self.prefix / "body.json"
        path.write_text(json.dumps({"site": True}))
        app.write_once(path, "replacement", "no-user")
        self.assertEqual(json.loads(path.read_text()), {"site": True})

    def test_planner_probe_is_explicit_and_synthetic(self):
        self.site["planner"] = self.full
        self.full["model"]["model"] = "fixture"
        secret = self.prefix / "secrets.env"
        secret.write_text("LLM_API_KEY=test-only\n")
        with mock.patch.object(app, "ENV_FILE", secret), mock.patch("httpx.post") as post:
            post.return_value.json.return_value = {"choices": [{"message": {"content": "OK"}}]}
            app.probe_planner(self.site)
            args = post.call_args.kwargs
            self.assertFalse(args["follow_redirects"])
            self.assertEqual(args["json"]["model"], "fixture")
            self.assertEqual(args["json"]["messages"], [{"role": "user", "content": "Reply with OK"}])
            post.return_value.json.return_value = {"choices": []}
            with self.assertRaisesRegex(ValueError, "No text"):
                app.probe_planner(self.site)
