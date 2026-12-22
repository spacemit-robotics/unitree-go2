# SPDX-License-Identifier: Apache-2.0
"""Select device models using the installed VoiceKit registry. No service or motor control."""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import subprocess
from tempfile import TemporaryDirectory
import tomllib
from urllib.parse import urlsplit

SPEECH = ("asr", "tts", "kws", "vad", "voiceprint")
MODULES = (*SPEECH, "intent", "planner")
KWS_RELEASE = "xiaojin-ft06j-s3e9-t070"
WEIGHTS = ("xiaojin-v1", KWS_RELEASE)
QWEN_ENDPOINT = "http://127.0.0.1:8063/v1/chat/completions"


def add_arguments(parser):
    parser.description = ("Stage one or more changes with set. Review them with list, then stop "
                          "interaction services before apply or rollback.")
    parser.epilog = "Use discard to cancel all pending changes. Start services manually when ready."
    actions = parser.add_subparsers(dest="operation", required=True)
    show = actions.add_parser("list", help="show installed settings, pending selections and registered presets")
    show.add_argument("module", choices=MODULES, nargs="?")
    select = actions.add_parser("set", help="stage a selection without touching the running services",
                                allow_abbrev=False)
    select.formatter_class = argparse.RawDescriptionHelpFormatter
    select.epilog = ("Examples (choose one or more):\n"
                     "  go2-agent models set asr qwen3-asr --backend gguf\n"
                     "  go2-agent models set asr sensevoice\n"
                     "  go2-agent models set tts kokoro_zh --voice zf_001\n"
                     "Run go2-agent models list to check pending changes.")
    select.add_argument("module", choices=MODULES)
    select.add_argument("name", help="registered preset, KWS release, planner model ID, or voiceprint off")
    select.add_argument("--a100-cores", help="K3 A100 IDs, e.g. 4,5")
    select.add_argument("--backend", choices=("smt", "gguf"),
                        help="local Qwen3-ASR, gguf for newer llama builds or smt for original 0.2.5")
    select.add_argument("--endpoint", help="full URL of an independently managed speech server")
    select.add_argument("--server-model", help="model ID accepted by that server")
    select.add_argument("--voice", help="TTS voice, when supported by the preset")
    select.add_argument("--database", help="voiceprint database path")
    select.add_argument("--base-url", help="planner API base URL, without a key")
    select.add_argument("--vision", action=argparse.BooleanOptionalAction, help="planner image support")
    select.add_argument("--context-window", type=int, help="planner token budget")
    actions.add_parser("discard", help="drop all pending changes")
    actions.add_parser("apply", help="check and install staged models while services are stopped")
    actions.add_parser("rollback", help="restore the previous settings while services are stopped")


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n"


def check_url(value):
    url = urlsplit(value)
    if (url.scheme not in ("http", "https") or not url.hostname or url.username is not None
            or url.query or url.fragment or "\\" in value or any(c.isspace() or ord(c) < 32 for c in value)):
        raise ValueError("Use an HTTP(S) URL without credentials, query or fragment")
    if url.port == 0:
        raise ValueError("Invalid port")


def destination(value):
    # Existing profiles may contain credentials. Never echo userinfo, the path, or query parameters.
    url = urlsplit(value)
    return url.hostname or "unknown host"


class VoiceKit:
    """Use a disposable module profile. The CLI default is a personal profile, not voicekitd's audio block."""

    def __init__(self, cli):
        self.cli = cli

    def call(self, module, action, current, *args):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            path.write_text(encode({module: current}))
            result = subprocess.run([self.cli, "--config", path, module, action, *args],
                                    capture_output=True, text=True, timeout=15,
                                    env={"PATH": "/usr/bin:/bin", "LANG": "C.UTF-8", "HOME": directory})
            if result.returncode:
                raise ValueError(f"VoiceKit rejected {module}. Check the preset and its options with models list.")
            if action == "set":
                # stdout includes inferred defaults. Persist only the explicit settings.
                return json.loads(path.read_text())[module]
            return json.loads(result.stdout)

    def schema(self, module, name=None):
        args = ["--model", name] if name else []
        desc = self.call(module, "info", {}, "--schema", *args)
        if not desc.get("x-native") or not desc.get("x-models"):
            raise ValueError(f"Missing native VoiceKit {module} registry")
        if name and name not in desc["x-models"]:
            raise ValueError(f"Unknown {module} preset")
        return desc

    def select(self, module, name, audio, options):
        current = audio.get(module, {})
        # Model Zoo registers energy, but its backend factory cannot instantiate it yet.
        if module == "vad" and name == "energy":
            raise ValueError("Energy VAD is not implemented. Use silero.")
        if module == "voiceprint" and name == "off":
            if options:
                raise ValueError("voiceprint off takes no options")
            audio.pop(module, None)
            return
        if module == "kws":
            if audio.get("wake", "kws") != "kws":
                raise ValueError("The device uses a different wake source")
            if name in WEIGHTS:
                options["model_dir"] = f"/var/lib/voicekit/.cache/models/kws/{name}"
                name = "xiaojin"
        desc = self.schema(module, name)
        props = desc["properties"]
        if module == "kws" and desc.get("x-input-channels") != 1:
            raise ValueError("Go2 needs a mono KWS preset after AEC")
        if "endpoint" in props and "endpoint" not in options:
            raise ValueError("Supply --endpoint for an external speech service")
        if "a100_cores" in props and current.get("model") != name:
            options.setdefault("a100_cores", "4,5")
        flags = []
        for key, value in options.items():
            if key not in props:
                raise ValueError(f"{module} preset does not support --{key.replace('_', '-')}")
            flags.extend(["--" + key.replace("_", "-"), value])
        audio[module] = self.call(module, "set", current, "--model", name, *flags)


def planner_config(text, changes):
    """Only edit simple assignments in the installed table, preserving comments and multiline skills."""
    expected = tomllib.loads(text)
    if "model" not in expected.get("planner", {}):
        raise ValueError("Planner disabled. Configure a full Go2 profile first.")
    expected["planner"]["model"].update(changes)
    if changes.get("context_window", 1) < 1:
        raise ValueError("Use a positive context window")
    header = re.search(r"(?m)^[ \t]*\[planner\.model\][ \t]*(?:#.*)?$", text)
    if not header:
        raise ValueError("Expected a [planner.model] table")
    start = header.end() + 1
    end = re.search(r"(?m)^[ \t]*\[", text[start:])
    stop = start + end.start() if end else len(text)
    table = text[start:stop]
    for key, value in changes.items():
        literal = json.dumps(value, ensure_ascii=False)
        scalar = r'''(?:"(?:\\.|[^"\\\n])*"|'[^'\n]*'|\d+|true|false)'''
        pattern = rf"(?m)^([ \t]*{key}[ \t]*=[ \t]*){scalar}([ \t]*(?:#.*)?)$"
        table, count = re.subn(pattern, lambda m: m[1] + literal + m[2], table)
        if not count:
            table = f"{key} = {literal}\n" + table
    result = text[:start] + table + text[stop:]
    if tomllib.loads(result) != expected:
        raise ValueError("Cannot edit this planner table without changing unrelated settings")
    return result


def stage(snapshot, args, kit, server):
    module, name = args.module, args.name
    if not name.strip() or any(ord(c) < 32 for c in name):
        raise ValueError("Invalid model name")
    if module == "intent":
        raise ValueError("Intent is pinned to the Go2 release and its fast command labels")
    options = {key: value for key, value in vars(args).items()
               if key not in ("action", "operation", "module", "name") and value is not None}
    if module == "planner":
        if options.keys() - {"base_url", "vision", "context_window"}:
            raise ValueError("Unexpected planner option")
        if "base_url" in options:
            check_url(options["base_url"])
        snapshot["robot"] = planner_config(snapshot["robot"], dict(model=name, **options))
        return
    voice = json.loads(snapshot["voice"])
    audio = voice["audio"]
    if "backend" in options and (module != "asr" or name != "qwen3-asr" or "endpoint" in options):
        raise ValueError("--backend is only available for local Qwen3-ASR")
    if "endpoint" in options:
        check_url(options["endpoint"])
    if "database" in options and not Path(options["database"]).is_absolute():
        raise ValueError("Use an absolute path for the voiceprint database")
    if module == "asr":
        old = snapshot["qwen"]
        snapshot["qwen"] = None
        if name == "qwen3-asr" and "endpoint" not in options:
            if not os.access(server, os.X_OK):
                raise ValueError(f"Missing model-zoo-asr launcher {server}")
            if "server_model" in options:
                raise ValueError("--server-model needs an external --endpoint")
            previous = json.loads(old) if old else {}
            cores = previous.get("a100_cores", [4, 5])
            backend = options.pop("backend", previous.get("backend", "smt"))
            if "a100_cores" in options:
                raw = options.pop("a100_cores")
                if not re.fullmatch(r"[0-7](,[0-7])*", raw):
                    raise ValueError("Use comma-separated A100 IDs in 0..7")
                cores = list(map(int, raw.split(",")))
                if len(set(cores)) != len(cores):
                    raise ValueError("Duplicate A100 core")
            profile = {"model": name, "a100_cores": cores, "threads": len(cores)}
            if backend != "smt":
                profile["backend"] = backend
            snapshot["qwen"] = encode(profile)
            options["endpoint"] = QWEN_ENDPOINT
        if (old is None) != (snapshot["qwen"] is None):
            # An external server may use the very same preset but a different server_model.
            audio.pop(module, None)
    kit.select(module, name, audio, options)
    if voice != json.loads(snapshot["voice"]):
        snapshot["voice"] = encode(voice)


def describe(module, snapshot, default):
    if module in ("planner", "intent"):
        site = tomllib.loads(snapshot["robot"])
        if module == "intent":
            return site["plugins"]["judge"]["model_id"]
        planner = site.get("planner", {}).get("model")
        if not planner:
            return "off"
        return (f"{planner['model']} ({destination(planner['base_url'])}, vision={planner.get('vision', False)}, "
                f"context={planner.get('context_window', 'default')})")
    audio = json.loads(snapshot["voice"])["audio"]
    if module == "voiceprint" and module not in audio:
        return "off"
    if module == "kws" and audio.get("wake", "kws") != "kws":
        return "off (HID)"
    cfg = audio.get(module, {})
    label = cfg.get("model", default)
    if module == "kws" and cfg.get("model_dir"):
        label += " / " + Path(cfg["model_dir"]).name
    if module == "asr" and snapshot["qwen"] is not None:
        cfg = json.loads(snapshot["qwen"])
        label += f" (managed, {cfg.get('backend', 'smt')})"
    elif cfg.get("endpoint"):
        label += f" (external {destination(cfg['endpoint'])})"
    if cfg.get("a100_cores"):
        label += " A100=" + ",".join(map(str, cfg["a100_cores"]))
    if cfg.get("voice"):
        label += " voice=" + cfg["voice"]
    return label


def show(module, live, pending, kit):
    for key in (module,) if module else MODULES:
        default = ""
        if key in SPEECH:
            desc = kit.schema(key)
            default = desc["properties"]["model"]["default"]
            names = desc["x-models"]
            if key == "vad":
                names = [n for n in names if n != "energy"]
            if key == "kws":
                names = [n for n in names if kit.schema(key, n).get("x-input-channels") == 1]
            choices = "registered: " + ", ".join(names)
            if key == "asr" and "qwen3-asr" in names:
                choices += " | local qwen3-asr: --backend gguf or --backend smt"
            if key == "kws" and "xiaojin" in names:
                choices += " | weights: " + ", ".join(WEIGHTS)
            if key == "voiceprint":
                choices += ", off"
        else:
            choices = "pinned" if key == "intent" else "configured API"
        current = describe(key, live, default)
        changed = ""
        if pending:
            proposed = describe(key, pending, default)
            if key == "planner":
                different = pending["robot"] != live["robot"]
            else:
                different = (json.loads(pending["voice"])["audio"].get(key)
                             != json.loads(live["voice"])["audio"].get(key))
            if current != proposed:
                changed = " -> " + proposed + " (pending)"
            elif different:
                changed = " (settings pending)"
        print(f"{key}: {current}{changed} | {choices}")


def atomic_write(path, text, *, like=None):
    with TemporaryDirectory(dir=path.parent) as directory:
        staged = Path(directory) / path.name
        with staged.open("x", encoding="utf-8", newline="") as fp:
            if like is not None:
                info = like.lstat()
                if not stat.S_ISREG(info.st_mode):
                    raise ValueError(f"Expected a regular configuration file: {like}")
                os.fchown(fp.fileno(), info.st_uid, info.st_gid)
                os.fchmod(fp.fileno(), stat.S_IMODE(info.st_mode) & 0o640)
            else:
                os.fchmod(fp.fileno(), 0o600)
            fp.write(text)
            fp.flush()
            os.fsync(fp.fileno())
        staged.replace(path)


def fingerprint(snapshot):
    return hashlib.sha256(encode(snapshot).encode()).hexdigest()


class Settings:
    """One staged batch and one rollback point. Never read secrets.env or change the body profile."""

    def __init__(self, directory, voice, qwen, robot):
        self.paths = dict(voice=voice, qwen=qwen, robot=robot)
        self.pending = directory / "models-pending.json"
        self.previous = directory / "models-previous.json"
        self.journal = directory / "models-switching.json"

    @contextmanager
    def lock(self, *, write=False, recovery=False):
        # Shared by start/enable and systemd preflight. Never wait for a conflicting transaction.
        fd = os.open(self.pending.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            try:
                fcntl.flock(fd, (fcntl.LOCK_EX if write else fcntl.LOCK_SH) | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError("Another Go2 configuration operation is in progress") from None
            if not recovery and self.journal.exists():
                raise ValueError("Interrupted model switch. Stop services and run models rollback.")
            yield
        finally:
            os.close(fd)

    def read(self):
        snapshot = {}
        for key, path in self.paths.items():
            if path.is_symlink() or not (path.is_file() or key == "qwen" and not path.exists()):
                raise ValueError(f"Expected a regular configuration file: {path}")
            snapshot[key] = path.read_bytes().decode() if path.exists() else None
        return snapshot

    def write(self, snapshot, replacing):
        """Update only the changed files. Don't overwrite an edit made during a download."""
        current = self.read()
        for key, path in self.paths.items():
            if snapshot[key] == replacing[key] or snapshot[key] == current[key]:
                continue
            if current[key] != replacing[key]:
                raise ValueError(f"Configuration changed during the switch. Check {path} before recovery.")
            if key == "qwen" and snapshot[key] is None:
                path.unlink()
            else:
                atomic_write(path, snapshot[key], like=path if path.exists() else self.paths["voice"])

    def load(self, path, live):
        state = json.loads(path.read_text())
        if state["base"] != fingerprint(live):
            raise ValueError(f"Device configuration changed since {path.name} was saved. Refusing to overwrite.")
        return state["settings"]

    def save(self, path, live, snapshot):
        if self.read() != live:
            raise ValueError("Device settings changed concurrently")
        atomic_write(path, encode({"base": fingerprint(live), "settings": snapshot}))

    def switch(self, operation, stopped, check, refresh):
        """The journal also blocks a boot-time preflight if a switch was interrupted."""
        stopped()
        live = self.read()
        if operation == "rollback" and self.journal.exists():
            interrupted = json.loads(self.journal.read_text())
            before, after = interrupted["before"], interrupted["after"]
            self.write(before, after)
            if (before["qwen"] is None) != (after["qwen"] is None):
                refresh()
            self.journal.unlink()
            return
        if operation == "rollback" and self.pending.exists():
            raise ValueError("Run models discard before rollback")
        source = self.pending if operation == "apply" else self.previous
        if not source.exists():
            raise ValueError(f"No saved settings for models {operation}")
        desired = self.load(source, live)
        atomic_write(self.journal, encode({"before": live, "after": desired}))
        publishing = False
        try:
            self.write(desired, live)
            check()
            if self.read() != desired:
                raise ValueError("Configuration changed while checking models")
            if (live["qwen"] is None) != (desired["qwen"] is None):
                publishing = True
                refresh()
            if desired != live:
                self.save(self.previous, desired, live)
        except BaseException:
            self.write(live, desired)
            if publishing:
                refresh()
            self.journal.unlink()
            raise
        self.pending.unlink(missing_ok=True)
        self.journal.unlink()
