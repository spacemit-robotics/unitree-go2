# SPDX-License-Identifier: Apache-2.0
"""Exercise the installed models command against temporary device profiles and simulated services."""
from contextlib import redirect_stdout
import importlib.util
import io
import json
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest import mock

HERE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("go2_agent", HERE / "go2_agent.py")
app = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(app)


class ModelsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = self.root = Path(tmp.name)
        (root / "systemd").mkdir()
        self.enterContext(mock.patch.multiple(
            app, PREFIX=root, SYSTEMD=root / "systemd", ROBOT=root / "robot.toml", ENV_FILE=root / "secrets.env",
            VOICE_CFG=root / "voicekit.json", QWEN_CFG=root / "go2-qwen3-asr.json",
            QWEN_SERVER=root / "spacemit-asr-qwen3", BODY_CFG=root / "body.json"))
        app.QWEN_SERVER.touch(mode=0o755)
        app.BODY_CFG.write_text("{}")
        self.robot = (HERE / "config/robot.toml").read_text().replace(
            '"REPLACE_WITH_VISION_MODEL"', '"sample" # preserve this')
        app.ROBOT.write_text(self.robot)
        app.ENV_FILE.write_text("LLM_API_KEY=NEVER_PRINT_OR_COPY")
        self.voice = {
            "audio": {"asr": {"model": "sensevoice", "provider": "spacemit", "threads": 2, "a100_cores": [4, 5]},
                      "tts": {"model": "matcha_zh_en", "speed": 1.1},
                      "kws": {"model_dir": "/cache/" + app.KWS_RELEASE, "threshold": 0.5},
                      "wake": "kws", "wake_ack": {"gain_db": 0, "file": "/custom.wav"}, "capture_device": "hw:2"},
            "users": {"omni-agent": "controller"}, "api": {"gateway": "http://localhost:8080"}}
        app.VOICE_CFG.write_text(json.dumps(self.voice))
        app.VOICE_CFG.chmod(0o640)
        self.settings = app.models.Settings(root, app.VOICE_CFG, app.QWEN_CFG, app.ROBOT)
        self.original = self.settings.read()
        self.check = self.enterContext(mock.patch.object(app, "check"))
        self.as_user = self.enterContext(mock.patch.object(app, "as_user"))
        self.refresh = self.enterContext(mock.patch.object(app, "run"))
        self.enterContext(mock.patch.object(app.os, "geteuid", return_value=0))
        self.state = "inactive"
        self.registry = {"asr": ["sensevoice", "qwen3-asr", "gemma4-asr"], "tts": ["matcha_zh_en", "kokoro_zh"],
                         "kws": ["xiaojin", "xiaojin-4mic"], "vad": ["silero", "energy", "new-vad"],
                         "voiceprint": ["campplus"]}
        self.native = True
        self.run = self.enterContext(mock.patch.object(subprocess, "run", side_effect=self.invoke))

    def invoke(self, cmd, **kwargs):
        if cmd[0] == "systemctl":
            self.assertEqual(cmd[1:4], ["show", "--property=ActiveState", "--value"])
            return subprocess.CompletedProcess(cmd, 0, stdout=(self.state + "\n\n") * len(cmd[4:]))
        cli, flag, path, module, action, *args = cmd
        self.assertEqual((cli, flag), (self.root / "bin/voicekit-cli", "--config"))
        self.assertEqual(path.parent, Path(kwargs["env"]["HOME"]))
        self.assertNotEqual(path, app.VOICE_CFG)
        profile = json.loads(path.read_text())
        self.assertEqual(list(profile), [module])
        current = profile[module]
        choices = self.registry[module]
        name = args[args.index("--model") + 1] if "--model" in args else choices[0]
        if name not in choices:
            return subprocess.CompletedProcess(cmd, 1, stderr="PRIVATE")
        if action == "info":
            self.assertIn("--schema", args)
            props = {"model": {"default": name}, "model_dir": {}}
            if name in ("qwen3-asr", "gemma4-asr"):
                props = {"endpoint": {}, "server_model": {}, "model": {"default": name}}
            elif module in ("asr", "tts"):
                props.update(a100_cores={}, provider={}, threads={})
            if name == "kokoro_zh":
                props["voice"] = {}
            if module == "voiceprint":
                props["database"] = {}
            schema = {"properties": props, "x-native": self.native, "x-models": choices,
                      "x-input-channels": 4 if name.endswith("-4mic") else 1}
            return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(schema))
        self.assertEqual(action, "set")
        if current.get("model", choices[0]) != name:
            current.clear()
        for key, value in zip(args[::2], args[1::2], strict=True):
            if key == "--a100-cores":
                value = list(map(int, value.split(",")))
                current.pop("threads", None)
            current[key[2:].replace("-", "_")] = value
        path.write_text(json.dumps(profile))
        return subprocess.CompletedProcess(cmd, 0, stdout='{"inferred":true}')

    def cli(self, *args):
        output = io.StringIO()
        with mock.patch.object(sys, "argv", ["go2-agent", "models", *args]), redirect_stdout(output):
            app.main()
        self.assertNotIn("NEVER_PRINT_OR_COPY", output.getvalue())
        return output.getvalue()

    def test_list_uses_installed_registry_and_is_read_only(self):
        output = self.cli("list")
        self.assertIn("--backend gguf", output)
        for label in ("new-vad", "xiaojin-v1", app.KWS_RELEASE, "laya-go2-pilot-q-v1", "sample", "voiceprint: off"):
            self.assertIn(label, output)
        self.assertNotIn("xiaojin-4mic", output)
        self.assertNotIn("energy", output)
        self.assertEqual(self.settings.read(), self.original)
        self.assertFalse(self.settings.pending.exists())
        self.check.assert_not_called()
        self.assertTrue(all(not call.args[0][2].exists() for call in self.run.call_args_list))
        self.native = False
        with self.assertRaisesRegex(ValueError, "native VoiceKit"):
            self.cli("list", "tts")

    def test_staging_preserves_device_and_applies_as_one_batch(self):
        self.cli("set", "asr", "qwen3-asr", "--a100-cores", "2,3,4")
        self.cli("set", "tts", "kokoro_zh", "--voice", "zf_001")
        self.cli("set", "kws", "xiaojin-v1")
        self.cli("set", "vad", "new-vad")
        self.cli("set", "voiceprint", "campplus", "--database", "/var/lib/voicekit/vp.db")
        self.assertEqual(self.settings.read(), self.original)
        self.check.assert_not_called()
        self.assertIn("managed", self.cli("list", "asr"))
        self.assertIn("pending", self.cli("list"))
        self.assertEqual(stat.S_IMODE(self.settings.pending.stat().st_mode), 0o600)
        self.cli("apply")
        self.check.assert_called_once_with(tomllib.loads(self.robot), prepare_audio=True)
        self.assertFalse(self.settings.pending.exists())
        self.assertEqual(stat.S_IMODE(self.settings.previous.stat().st_mode), 0o600)
        self.assertEqual(stat.S_IMODE(app.QWEN_CFG.stat().st_mode), 0o640)
        self.assertEqual(json.loads(app.QWEN_CFG.read_text()),
                         {"model": "qwen3-asr", "threads": 3, "a100_cores": [2, 3, 4]})
        self.voice["audio"].update(
            asr={"model": "qwen3-asr", "endpoint": app.QWEN_ENDPOINT},
            tts={"model": "kokoro_zh", "voice": "zf_001", "a100_cores": [4, 5]},
            kws={"model": "xiaojin", "threshold": 0.5, "model_dir": "/var/lib/voicekit/.cache/models/kws/xiaojin-v1"},
            vad={"model": "new-vad"}, voiceprint={"model": "campplus", "database": "/var/lib/voicekit/vp.db"})
        self.assertEqual(json.loads(app.VOICE_CFG.read_text()), self.voice)
        self.refresh.assert_not_called()
        self.cli("rollback")
        self.assertEqual(self.settings.read(), self.original)

    def test_existing_enabled_target_switches_between_external_managed_and_native(self):
        app.publish(app.unit_files(tomllib.loads(self.robot), {}))
        unit = app.SYSTEMD / app.service("asr")
        self.cli("set", "asr", "qwen3-asr", "--endpoint", app.QWEN_ENDPOINT, "--server-model", "external")
        self.cli("apply")
        self.assertFalse(app.managed_asr())
        self.assertFalse(unit.exists())
        self.cli("set", "asr", "qwen3-asr")
        self.cli("apply")
        self.assertIn("Type=notify", unit.read_text())
        self.assertIn("go2-agent-asr.service", (app.SYSTEMD / app.TARGET).read_text())
        self.assertNotIn("server_model", json.loads(app.VOICE_CFG.read_text())["audio"]["asr"])
        self.cli("set", "asr", "sensevoice")
        self.cli("apply")
        self.assertFalse(unit.exists())
        self.assertFalse(app.managed_asr())
        self.assertEqual(json.loads(app.VOICE_CFG.read_text())["audio"]["asr"],
                         {"model": "sensevoice", "a100_cores": [4, 5]})
        self.assertEqual(self.refresh.call_args_list, [mock.call("systemctl", "daemon-reload")] * 3)

    def test_invalid_selections_do_not_erase_pending_batch(self):
        self.cli("set", "kws", app.KWS_RELEASE)
        staged = self.settings.pending.read_bytes()
        for args in [("asr", "bad"), ("intent", "anything"), ("kws", "xiaojin-4mic"), ("vad", "energy"),
                     ("asr", "sensevoice", "--backend", "gguf"), ("tts", "kokoro_zh", "--backend", "smt"),
                     ("asr", "qwen3-asr", "--endpoint", app.QWEN_ENDPOINT, "--backend", "gguf"),
                     ("asr", "qwen3-asr", "--a100-cores", "4,4"), ("asr", "qwen3-asr", "--a100-cores", "8"),
                     ("asr", "gemma4-asr"), ("asr", "qwen3-asr", "--endpoint", "http://foo:key@localhost/v1"),
                     ("asr", "qwen3-asr", "--endpoint", app.QWEN_ENDPOINT, "--a100-cores", "4,5"),
                     ("planner", "test", "--base-url", "https://example.org/v1?key=secret"),
                     ("tts", "matcha_zh_en", "--voice", "unsupported")]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.cli("set", *args)
            self.assertEqual(self.settings.pending.read_bytes(), staged)
        app.QWEN_SERVER.unlink()
        with self.assertRaisesRegex(ValueError, "launcher"):
            self.cli("set", "asr", "qwen3-asr")
        self.cli("discard")
        self.assertFalse(self.settings.pending.exists())
        self.assertEqual(self.settings.read(), self.original)

    def test_local_runtime_preflight_is_early_and_preserves_the_batch(self):
        self.state = "active"
        self.cli("set", "kws", app.KWS_RELEASE)
        staged = self.settings.pending.read_bytes()
        self.as_user.side_effect = subprocess.CalledProcessError(1, "launcher")
        with self.assertRaises(subprocess.CalledProcessError):
            self.cli("set", "asr", "qwen3-asr")
        self.as_user.assert_called_once_with("voicekit", app.QWEN_SERVER, "--a100-cores", "4,5",
                                             "--backend", "smt", "--check-runtime")
        self.assertEqual(self.settings.pending.read_bytes(), staged)
        self.assertEqual(self.settings.read(), self.original)
        self.cli("set", "asr", "qwen3-asr", "--endpoint", app.QWEN_ENDPOINT)
        self.assertEqual(self.as_user.call_count, 1)
        self.refresh.assert_not_called()

    def test_gguf_is_explicit_and_stays_local_to_the_launcher(self):
        self.cli("set", "asr", "qwen3-asr", "--backend", "gguf", "--a100-cores", "2,3")
        self.assertIn("managed, gguf", self.cli("list", "asr"))
        self.cli("apply")
        self.assertNotIn("backend", json.loads(app.VOICE_CFG.read_text())["audio"]["asr"])
        self.assertEqual(json.loads(app.QWEN_CFG.read_text())["backend"], "gguf")
        self.cli("set", "asr", "qwen3-asr", "--a100-cores", "4,5")
        self.as_user.assert_called_with("voicekit", app.QWEN_SERVER, "--a100-cores", "4,5",
                                        "--backend", "gguf", "--check-runtime")
        self.cli("set", "asr", "qwen3-asr", "--backend", "smt")
        self.assertIn("managed, smt", self.cli("list", "asr"))
        self.cli("apply")
        self.assertNotIn("backend", json.loads(app.QWEN_CFG.read_text()))
        self.cli("rollback")
        self.assertEqual(json.loads(app.QWEN_CFG.read_text())["backend"], "gguf")

    def test_disabled_voiceprint_and_hid(self):
        self.voice["audio"].update(wake="hid", voiceprint={"model": "campplus"})
        app.VOICE_CFG.write_text(json.dumps(self.voice))
        with self.assertRaisesRegex(ValueError, "wake source"):
            self.cli("set", "kws", "xiaojin-v1")
        self.cli("set", "voiceprint", "off")
        self.cli("apply")
        self.assertNotIn("voiceprint", json.loads(app.VOICE_CFG.read_text())["audio"])

    def test_planner_preserves_all_other_fields_comments_skills_and_secrets(self):
        self.cli("set", "planner", "new/model", "--base-url", "https://example.org/v1",
                 "--context-window", "16384", "--no-vision")
        self.assertNotIn("NEVER_PRINT_OR_COPY", self.settings.pending.read_text())
        self.cli("apply")
        expected = tomllib.loads(self.robot)
        expected["planner"]["model"].update(model="new/model", base_url="https://example.org/v1",
                                            context_window=16384, vision=False)
        self.assertEqual(app.toml(app.ROBOT), expected)
        self.assertIn('"new/model" # preserve this', app.ROBOT.read_text())
        self.assertEqual(app.ENV_FILE.read_text(), "LLM_API_KEY=NEVER_PRINT_OR_COPY")
        self.assertEqual(self.settings.read()["voice"], self.original["voice"])
        app.ROBOT.write_text(self.robot.split("[planner.model]")[0])
        with self.assertRaisesRegex(ValueError, "disabled"):
            self.cli("set", "planner", "model")

    def test_active_or_unknown_services_block_writes(self):
        self.cli("set", "asr", "qwen3-asr")
        for state in ("active", "activating", "deactivating", "reloading", "unknown", ""):
            with self.subTest(state=state), self.assertRaises(ValueError):
                self.state = state
                self.cli("apply")
        self.assertEqual(self.settings.read(), self.original)
        self.check.assert_not_called()

    def test_external_destination_does_not_expose_secrets(self):
        app.ROBOT.write_text(self.robot.replace("127.0.0.1:8000/v1", "user:SECRET@example.org/v1/KEY?token=TOKEN"))
        output = self.cli("list", "planner")
        self.assertIn("example.org", output)
        for value in ("SECRET", "KEY", "TOKEN"):
            self.assertNotIn(value, output)

    def test_unmanaged_unit_blocks_apply_before_creating_journal(self):
        app.publish(app.unit_files(tomllib.loads(self.robot), {}))
        existing = app.SYSTEMD / app.service("asr")
        existing.write_text("external service")
        self.cli("set", "asr", "qwen3-asr")
        with self.assertRaisesRegex(ValueError, "Refusing"):
            self.cli("apply")
        self.assertEqual(existing.read_text(), "external service")
        self.assertFalse(self.settings.journal.exists())
        self.assertEqual(self.settings.read(), self.original)
        self.check.assert_not_called()

    def test_out_of_band_change_blocks_apply_and_rollback(self):
        self.cli("set", "tts", "kokoro_zh")
        app.ROBOT.write_text(self.robot + "\n")
        with self.assertRaisesRegex(ValueError, "changed"):
            self.cli("apply")
        self.cli("discard")
        self.cli("set", "tts", "kokoro_zh")
        self.cli("apply")
        app.ROBOT.write_text(self.robot)
        with self.assertRaisesRegex(ValueError, "changed"):
            self.cli("rollback")
        self.assertEqual(app.ROBOT.read_text(), self.robot)

    def test_manual_edit_during_prepare_is_preserved(self):
        self.cli("set", "asr", "qwen3-asr")
        edited = self.robot + "# edited during download"
        self.check.side_effect = lambda *a, **kw: app.ROBOT.write_text(edited)
        with self.assertRaisesRegex(ValueError, "changed"):
            self.cli("apply")
        self.assertEqual(self.settings.read(), dict(self.original, robot=edited))

    def test_reselecting_current_preset_preserves_settings_and_rollback_point(self):
        self.cli("set", "asr", "qwen3-asr", "--a100-cores", "1,2,3")
        self.cli("apply")
        self.cli("set", "asr", "qwen3-asr")
        self.cli("apply")
        self.assertIn("A100=1,2,3", self.cli("list", "asr"))
        self.cli("rollback")
        self.assertEqual(self.settings.read(), self.original)

    def test_core_preferences_are_scoped_to_the_selected_module(self):
        self.cli("set", "asr", "sensevoice", "--a100-cores", "2,3")
        self.cli("apply")
        current = json.loads(app.VOICE_CFG.read_text())
        self.assertEqual(current["audio"]["asr"], {"model": "sensevoice", "provider": "spacemit",
                                                   "a100_cores": [2, 3]})
        self.assertEqual(current["audio"]["tts"], self.voice["audio"]["tts"])
        self.assertFalse(app.QWEN_CFG.exists())

    def test_symlink_is_not_followed_even_when_target_is_missing(self):
        app.QWEN_CFG.symlink_to(self.root / "missing")
        with self.assertRaisesRegex(ValueError, "regular"):
            self.cli("set", "asr", "qwen3-asr")
        self.assertTrue(app.QWEN_CFG.is_symlink())
        self.assertFalse(self.settings.pending.exists())

    def test_failed_prepare_restores_files_keeps_stage_and_last_backup(self):
        self.cli("set", "tts", "kokoro_zh")
        self.cli("apply")
        live = self.settings.read()
        previous = self.settings.previous.read_bytes()
        self.cli("set", "asr", "qwen3-asr")
        self.cli("set", "planner", "new-model")
        self.check.side_effect = ValueError("download failed")
        with self.assertRaisesRegex(ValueError, "download failed"):
            self.cli("apply")
        self.assertEqual(self.settings.read(), live)
        self.assertEqual(self.settings.previous.read_bytes(), previous)
        self.assertTrue(self.settings.pending.exists())
        self.assertFalse(self.settings.journal.exists())

    def test_publish_failure_restores_service_dependencies(self):
        app.publish(app.unit_files(tomllib.loads(self.robot), {}))
        files = {p.name: p.read_text() for p in app.SYSTEMD.iterdir()}
        self.cli("set", "asr", "qwen3-asr")
        self.refresh.side_effect = [OSError("reload failed"), None]
        with self.assertRaisesRegex(OSError, "reload failed"):
            self.cli("apply")
        self.assertEqual({p.name: p.read_text() for p in app.SYSTEMD.iterdir()}, files)
        self.assertEqual(self.settings.read(), self.original)

    def test_lock_and_interrupted_switch_block_preflight_until_recovery(self):
        with self.settings.lock(write=True), self.assertRaisesRegex(ValueError, "in progress"):
            self.cli("set", "tts", "kokoro_zh")
        self.cli("set", "asr", "qwen3-asr")
        candidate = self.settings.load(self.settings.pending, self.original)
        self.settings.journal.write_text(json.dumps({"before": self.original, "after": candidate}))
        app.VOICE_CFG.write_text(candidate["voice"])
        with mock.patch.object(sys, "argv", ["go2-agent", "preflight"]), \
                self.assertRaisesRegex(ValueError, "Interrupted"):
            app.main()
        self.cli("rollback")
        self.assertEqual(self.settings.read(), self.original)
        self.assertFalse(self.settings.journal.exists())


class UpgradeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        source, prefix = root / "rootfs", root / "installed"
        self.backup = root / "installed.previous"
        self.enterContext(mock.patch.multiple(app, SOURCE=source, PREFIX=prefix, ROBOT=root / "robot.toml",
                                              BODY_CFG=root / "body.json", VOICE_CFG=root / "voicekit.json",
                                              QWEN_CFG=root / "qwen.json"))
        for base, version in ((source, "new"), (prefix, "old")):
            (base / app.SHARE).mkdir(parents=True)
            (base / app.SHARE / "run.sh").touch()
            (base / "bin").mkdir()
            (base / "bin/go2-agent").write_text(version)
        app.ROBOT.write_text("# customized\n")
        app.VOICE_CFG.write_text('{"device": "custom"}')
        self.settings = app.models.Settings(root, app.VOICE_CFG, app.QWEN_CFG, app.ROBOT)
        self.before = self.settings.read()
        self.stop_check = self.enterContext(mock.patch.object(app, "require_stopped"))
        self.enterContext(mock.patch.object(app, "wheels", return_value=[]))
        self.enterContext(mock.patch.object(app, "http_dependency", return_value="local"))
        self.enterContext(mock.patch.object(app.os, "umask"))
        self.run = self.enterContext(mock.patch.object(app, "run"))
        self.check = self.enterContext(mock.patch.object(app, "check"))

    def test_program_only_and_no_overwrite_of_backup(self):
        app.upgrade(self.settings)
        self.stop_check.assert_called_once()
        self.assertEqual((app.PREFIX / "bin/go2-agent").read_text(), "new")
        self.assertEqual((self.backup / "bin/go2-agent").read_text(), "old")
        self.assertEqual(self.settings.read(), self.before)
        self.check.assert_called_once_with({}, prepare_audio=True)
        self.assertNotIn("systemctl", [c.args[0] for c in self.run.call_args_list])
        with self.assertRaisesRegex(ValueError, "backup"):
            app.upgrade(self.settings)

    def test_failed_check_or_copy_restores_old_program(self):
        for step in (self.run, self.check):
            step.side_effect = ValueError("failed")
            with self.assertRaisesRegex(ValueError, "failed"):
                app.upgrade(self.settings)
            step.side_effect = None
            self.assertEqual((app.PREFIX / "bin/go2-agent").read_text(), "old")
            self.assertFalse(self.backup.exists())
            self.assertEqual(self.settings.read(), self.before)

    def test_refuses_running_services_and_pending_changes(self):
        self.stop_check.side_effect = ValueError("service active")
        with self.assertRaisesRegex(ValueError, "active"):
            app.upgrade(self.settings)
        self.settings.pending.touch()
        with self.assertRaisesRegex(ValueError, "pending"):
            app.upgrade(self.settings)
        self.assertFalse(self.backup.exists())
        self.run.assert_not_called()


class InstalledLayoutTest(unittest.TestCase):
    def test_installed_isolated_interpreter_loads_helper(self):
        with tempfile.TemporaryDirectory() as root:
            cli = Path(root) / "bin/go2-agent"
            cli.parent.mkdir()
            shutil.copyfile(HERE / "go2_agent.py", cli)
            src = Path(root) / app.SHARE / "src"
            src.mkdir(parents=True)
            shutil.copyfile(HERE / "src/go2_models.py", src / "go2_models.py")
            result = subprocess.run([sys.executable, "-I", "-B", cli, "models", "--help"],
                                    capture_output=True, text=True, check=True)
            self.assertIn("rollback", result.stdout)
            result = subprocess.run([sys.executable, "-I", "-B", cli, "models", "set", "--help"],
                                    capture_output=True, text=True, check=True)
            self.assertIn("models set asr qwen3-asr --backend gguf", result.stdout)
