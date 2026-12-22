#!/usr/bin/python3 -I
# SPDX-License-Identifier: Apache-2.0
"""Prepare and run the optional Go2 integration. Never launch locomotion or arm a robot."""
import argparse
import grp
import hashlib
import json
import os
from pathlib import Path
import pwd
import shlex
import shutil
import stat
import subprocess
import sys
import tomllib
from tempfile import TemporaryDirectory
from urllib.request import urlopen

SOURCE = Path(__file__).resolve().parents[1]
PREFIX = Path("/opt/unitree-go2-agent")
SHARE = Path("share/unitree_go2/omni_agent")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str((HERE if HERE.name == "omni_agent" else SOURCE / SHARE) / "src"))
import go2_models as models  # noqa: E402

AGENT = "omni-agent"
BODY = "unitree-go2-agent"
VOICE = "voicekit"
ROBOT = Path("/etc/omni-agent/robot.toml")
ENV_FILE = ROBOT.with_name("secrets.env")
HARDWARE = Path("/etc/unitree-go2/robot.yaml")
BODY_CFG = Path("/etc/unitree-go2-agent/body.json")
VOICE_CFG = Path("/etc/voicekit/voicekit.json")
QWEN_CFG = VOICE_CFG.with_name("go2-qwen3-asr.json")
QWEN_SERVER = PREFIX / "bin/spacemit-asr-qwen3"
QWEN_ENDPOINT = models.QWEN_ENDPOINT
PYTHON = PREFIX / "venv/bin/python"
LAUNCHER = PREFIX / "venv/bin/omni-agent"
DAEMON = PREFIX / "bin/voicekitd"
MODELS = PREFIX / "models"
# Bianbu 4.0.8 ships httpcore 1.0.9 with h11 0.14. Pip requires h11 >= 0.16.
# Offer the verified upstream wheel to the private venv's offline resolver.
H11_URL = ("https://files.pythonhosted.org/packages/04/4b/"
           "29cac41a4d98d144bf5f6d33995617b185d14b22401f75ca86f384e87ff1/h11-0.16.0-py3-none-any.whl")
H11_SHA256 = "63cf8bbe7522de3bf65932fda1d9c2772064ffb3dae62d55932da54b31cb6c86"
H11_BYTES = 37515
KWS_RELEASE = models.KWS_RELEASE
ACK_URL = "https://archive.spacemit.com/spacemit-ai/model_zoo/assets/audio/006_im_here.wav"
ACK_SHA256 = "87e4af61d6277fd9d5dd9301c3f189e57573072aae72ab8681d2f0010a9411ab"
ACK_BYTES = 39468
EP_MIN = "2.0.8"
# K3 placement belongs to this application. VoiceKit and Omni Agent remain board-independent.
JUDGE_ENV = ("SPACEMIT_EP_INTRA_THREAD_AFFINITY=14;15",)
VOICE_ENV = ("SPACEMIT_EP_INTRA_THREAD_AFFINITY=12;13", "SPACEMIT_TTS_EP_THREADS=2",
             "SPACEMIT_TTS_ACOUSTIC_PROVIDER=spacemit", "SPACEMIT_TTS_VOCODER_PROVIDER=spacemit",
             "AEC_CAPTURE_RT_PRIO=5")


def run(*args, **kwargs):
    subprocess.run(args, check=True, **kwargs)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def toml(path):
    return tomllib.loads(path.read_text(encoding="utf-8"))


def wheels(prefix):
    result = []
    for package in ("omni-agent", "spacemit-intent"):
        files = list((prefix / "share" / package / "wheels").glob("*.whl"))
        require(len(files) == 1, f"Expected one {package} wheel, found {files}. Use a clean staging prefix.")
        result.append(files[0])
    return result


def verified_asset(directory, url, digest, size, label, *, download):
    path = directory / url.rsplit("/", 1)[1]
    if not path.exists() and download:
        path.parent.mkdir(parents=True, exist_ok=True)
        with urlopen(url, timeout=30) as response:
            payload = response.read(size + 1)
        require(hashlib.sha256(payload).hexdigest() == digest, f"Incorrect {label} SHA256")
        with TemporaryDirectory(dir=path.parent) as tmp:
            staged = Path(tmp) / path.name
            staged.write_bytes(payload)
            staged.replace(path)
    require(path.is_file() and not path.is_symlink() and hashlib.sha256(path.read_bytes()).hexdigest() == digest,
            f"Missing or invalid {label}: {path}")
    return path


def http_dependency(prefix, *, download=False):
    return verified_asset(prefix / SHARE / "wheels", H11_URL, H11_SHA256, H11_BYTES, "h11 wheel",
                          download=download)


def wake_ack(prefix, *, download=False):
    return verified_asset(prefix / SHARE / "audio", ACK_URL, ACK_SHA256, ACK_BYTES, "wake sound",
                          download=download)


def voice_config(source, *, qwen=False):
    """Apply the Go2 defaults only to a new device profile."""
    voice = json.loads((source / "share/voicekit/robot.json").read_text())
    audio = voice["audio"]
    audio["kws"]["model_dir"] = f"/var/lib/{VOICE}/.cache/models/kws/{KWS_RELEASE}"
    for name in ("asr", "tts"):
        if name in audio:
            audio[name].update(threads=2, a100_cores=[4, 5], provider="spacemit")
    if qwen:
        # VoiceKit uses the HTTP client. Its local EP options belong to the server instead.
        audio["asr"] = {"model": "qwen3-asr", "endpoint": QWEN_ENDPOINT}
    clip = wake_ack(source)
    audio["wake_ack"] = {"file": str(PREFIX / clip.relative_to(source)), "gain_db": -18}
    if "api" in voice:
        voice["api"]["python"] = str(PYTHON)
    return voice


def prepare_las2(script, directory, *, offline):
    """Use VSLAM's pinned digest and downloader without depending on the build user's HOME."""
    model = directory / "LAS2_M_288x384.fp16.onnx"
    require(script.is_file(), f"Missing VSLAM downloader: {script}")
    require(not model.is_symlink(), f"Refusing linked LAS2 weight: {model}")
    require(not offline or model.is_file(), f"Missing offline LAS2 weight: {model}")
    directory.mkdir(parents=True, exist_ok=True)
    # The upstream script takes its destination from HOME and checks an existing
    # file before any network access. Never let it overwrite an unverified asset.
    with TemporaryDirectory(dir=directory) as tmp:
        staged = Path(tmp) / ".cache/models/vision" / model.name
        staged.parent.mkdir(parents=True)
        cmd = ("bash", script, "--las2-only")
        env = dict(os.environ, HOME=tmp)
        if model.is_file():
            os.link(model, staged)
            try:
                run(*cmd, env=env)
                return
            except subprocess.CalledProcessError:
                if offline:
                    raise
                staged.unlink()
        run(*cmd, env=env)
        staged.replace(model)


def prepare(policies, navigation_models=None):
    """Called by the Agent target after the native components have been installed."""
    wheels(SOURCE)
    require((SOURCE / "bin/voicekitd").is_file(), "Missing VoiceKit device build")
    require(os.access(SOURCE / "bin/voicekit-cli", os.X_OK), "Missing VoiceKit model selector")
    site = toml(SOURCE / SHARE / "config/robot.toml")
    judge = site["plugins"]["judge"]
    require(Path(judge["model_dir"]) == MODELS / judge["model_id"], "Inconsistent Intent release path")
    package = SOURCE / f"lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages"
    require((package / "spacemit_intent/models.py").is_file(), f"Missing SDK binding in {package}")
    sys.path.insert(0, str(package))
    from spacemit_intent.models import ensure_model
    offline = os.environ.get("GO2_AGENT_OFFLINE") == "1"
    http_dependency(SOURCE, download=not offline)
    wake_ack(SOURCE, download=not offline)
    model = ensure_model(judge["model_id"], root=SOURCE / "models", offline=offline,
                         archive=os.environ.get("GO2_AGENT_INTENT_ARCHIVE"))
    print(f"Verified Intent {judge['model_id']} in {model}", flush=True)
    command = [sys.executable, "-B", policies, "--output", SOURCE / "share/unitree_go2/policy"]
    if offline:
        command.append("--check")
    run(*command)
    if navigation_models is not None:
        run(*command, "--follow")
        prepare_las2(navigation_models, SOURCE / "models/vision", offline=offline)


def account(user):
    try:
        grp.getgrnam(user)
    except KeyError:
        run("addgroup", "--system", user)
    try:
        info = pwd.getpwnam(user)
        require(info.pw_uid != 0 and info.pw_gid == grp.getgrnam(user).gr_gid, f"Unexpected user {user}")
    except KeyError:
        run("adduser", "--system", "--ingroup", user, "--no-create-home", "--home", f"/var/lib/{user}", user)


def write_once(path, data, group):
    if path.exists():
        print(f"Keeping {path}")
        return
    run("install", "-d", "-o", "root", "-g", group, "-m", "0750", path.parent)
    with path.open("x", encoding="utf-8") as dst:
        os.fchown(dst.fileno(), 0, grp.getgrnam(group).gr_gid)
        os.fchmod(dst.fileno(), 0o640)
        dst.write(data)


def body_config(template, identity, fast_only):
    cfg = json.loads(template.read_text())
    if identity.is_file():
        import yaml
        robot = yaml.safe_load(identity.read_text())["robot"]
        cfg.update(go2_robot=robot["id"], ros_domain_id=robot["ros_domain_id"])
    if fast_only:
        cfg.update(navigation={"backend": "none"}, camera={"backend": "none"})
    return cfg


def install(fast_only, *, qwen=False, backend=None):
    """First installation only. Don't replace an existing deployment or user settings."""
    require(not PREFIX.exists(), f"{PREFIX} already exists. Refusing to overwrite an installation.")
    wheels(SOURCE)
    require((SOURCE / SHARE / "run.sh").is_file(), "Install from the SDK rootfs")
    require(not backend or qwen, "--backend requires --asr qwen3-asr")
    profile = None
    if qwen:
        require(not os.path.lexists(VOICE_CFG) and not os.path.lexists(QWEN_CFG),
                "Existing speech configuration. Install without --asr and use models set afterwards.")
        require(os.access(SOURCE / "bin/spacemit-asr-qwen3", os.X_OK),
                "Rebuild with the model-zoo-asr Qwen3-ASR launcher")
        profile = {"model": "qwen3-asr", "a100_cores": [4, 5], "threads": 2}
        if backend == "gguf":
            profile["backend"] = backend
    voice = voice_config(SOURCE, qwen=qwen)
    for user in (VOICE, AGENT, BODY):
        account(user)
        state = Path("/var/lib") / user
        if not state.exists():
            run("install", "-d", "-m", "0700" if user == BODY else "0750", "-o", user, "-g", user, state)
    config = SOURCE / SHARE / "config"
    body = body_config(config / "body.json", HARDWARE, fast_only)
    robot = (config / "robot.toml").read_text()
    if fast_only:
        robot = robot.split("[planner.model]", 1)[0]
    install_program(profile)
    write_once(VOICE_CFG, json.dumps(voice, indent=2) + "\n", VOICE)
    if qwen:
        write_once(QWEN_CFG, json.dumps(profile, indent=2) + "\n", VOICE)
    write_once(BODY_CFG, json.dumps(body, ensure_ascii=False, indent=2) + "\n", BODY)
    write_once(ROBOT, robot, AGENT)
    print(f"Installed. No services started. Check {BODY_CFG} and {ROBOT}.")
    if "planner" in toml(ROBOT):
        print(f"Configure the model endpoint and a root-only {ENV_FILE} before starting.")


def check_asr_runtime(profile):
    """Let the ASR launcher check its server flags without downloading or loading models."""
    cores = ",".join(map(str, profile["a100_cores"]))
    as_user(VOICE, QWEN_SERVER, "--a100-cores", cores, "--backend", profile.get("backend", "smt"), "--check-runtime")


def install_program(profile=None):
    """Build the private venv at its final path. Entry point shebangs are absolute."""
    os.umask(0o022)
    # A failed copy or pip invocation must not leave a half-installed service tree.
    PREFIX.mkdir()
    try:
        shutil.copytree(SOURCE, PREFIX, symlinks=True, dirs_exist_ok=True)
        run("chmod", "-R", "u=rwX,go=rX", PREFIX)
        if profile is not None:
            check_asr_runtime(profile)
        run("/usr/bin/python3", "-m", "venv", "--system-site-packages", PREFIX / "venv")
        run(PYTHON, "-I", "-m", "pip", "install", "--no-index", "--find-links", http_dependency(PREFIX),
            *wheels(PREFIX))
        run(PYTHON, "-I", "-B", "-c", "import spacemit_intent.models, omni_agent.plugins.intent, httpx")
    except BaseException:
        shutil.rmtree(PREFIX)
        raise


def upgrade(settings):
    """Keep the previous program and reuse the existing device configuration."""
    previous = PREFIX.with_name(PREFIX.name + ".previous")
    require(not SOURCE.is_relative_to(PREFIX) and not PREFIX.is_relative_to(SOURCE)
            and (SOURCE / SHARE / "run.sh").is_file(), "Run upgrade from the new SDK rootfs")
    require(not PREFIX.is_symlink() and (PREFIX / "bin/go2-agent").is_file()
            and (PREFIX / SHARE / "run.sh").is_file(), f"No existing Go2 Agent installation at {PREFIX}")
    require(not os.path.lexists(previous), f"Archive the existing backup before upgrading: {previous}")
    require(not settings.pending.exists(), "Apply or discard pending model changes before upgrading")
    require_stopped()
    settings.read()
    wheels(SOURCE)
    http_dependency(SOURCE)
    PREFIX.rename(previous)
    try:
        install_program()
        check(toml(ROBOT), prepare_audio=True)
    except BaseException:
        if PREFIX.exists():
            shutil.rmtree(PREFIX)
        previous.rename(PREFIX)
        raise
    print(f"Upgraded. Backup: {previous}. Services remain stopped. Run go2-agent start when ready.")


def managed_asr():
    # Never infer ownership of a running server from the client's URL.
    return os.path.lexists(QWEN_CFG)


def validate(site, voice, body):
    require(site["runtime"] == {"socket": body["socket"], "group": BODY} and body["socket_group"] == BODY
            and body["socket"] == "/run/unitree-go2-agent/body.sock",
            "Body socket or group mismatch")
    plugin = site["plugins"]["voice"]
    require(plugin["provider"] == "voicekit" and voice.get("audio") and
            plugin["socket"] == str(Path(voice["runtime"]) / "voice.sock") == "/run/voicekit/voice.sock" and
            plugin["group"] == voice["group"] == VOICE and voice["users"].get(AGENT) == "controller",
            "VoiceKit device profile and controller grant required")
    if managed_asr():
        asr = voice["audio"].get("asr", {})
        require(QWEN_CFG.is_file() and not QWEN_CFG.is_symlink() and os.access(QWEN_SERVER, os.X_OK),
                f"Check {QWEN_CFG} and the model-zoo-asr launcher {QWEN_SERVER}")
        require(isinstance(asr, dict) and asr.get("model") == "qwen3-asr" and asr.get("endpoint") == QWEN_ENDPOINT
                and asr.get("server_model", "qwen3-asr") == "qwen3-asr",
                f"Local ASR requires qwen3-asr at {QWEN_ENDPOINT}. Move {QWEN_CFG} aside for external ASR.")
    ack = voice["audio"].get("wake_ack")
    if isinstance(ack, dict) and ack.get("file") == str(PREFIX / SHARE / "audio" / ACK_URL.rsplit("/", 1)[1]):
        wake_ack(PREFIX)
    judge = site["plugins"]["judge"]
    expected = toml(PREFIX / SHARE / "config/robot.toml")["plugins"]["judge"]
    require(all(judge.get(k) == expected[k] for k in ("provider", "engine", "model_id", "model_dir"))
            and "setup" not in judge, "Use the Intent release pinned by this Go2 build")
    require(isinstance(judge.get("threads"), int) and isinstance(judge.get("pad_multiple"), int),
            "Set the Intent thread count and pad multiple")
    if "planner" in site:
        model = site["planner"]["model"]
        require(model.get("model") and "REPLACE_WITH" not in model["model"], "Set planner.model.model")
        require(model.get("base_url", "").startswith(("http://", "https://")), "Set planner.model.base_url")
        info = ENV_FILE.lstat()
        require(stat.S_ISREG(info.st_mode) and info.st_uid == 0 and not info.st_mode & 0o077,
                f"Use a regular root-owned {ENV_FILE}, mode 0600")
    return judge


def check_ep():
    # Check the distro package, never accept a temporary LD_LIBRARY_PATH as a substitute.
    pkg = "spacemit-onnxruntime"
    query = subprocess.run(["dpkg-query", "-W", "-f=${db:Status-Status} ${Version}", pkg],
                           text=True, capture_output=True)
    status, _, version = query.stdout.strip().partition(" ")
    require(query.returncode == 0 and status == "installed" and version and
            subprocess.run(["dpkg", "--compare-versions", version, "ge", EP_MIN]).returncode == 0,
            f"Go2 requires {pkg} >= {EP_MIN} for Laya and TTS (found {query.stdout.strip() or 'missing'}). "
            "Upgrade the system package before starting.")


def as_user(user, *args):
    run("runuser", "-u", user, "--", "env", "-i", "PATH=/usr/sbin:/usr/bin:/bin", "LANG=C.UTF-8",
        f"HOME=/var/lib/{user}", "PYTHONDONTWRITEBYTECODE=1", *args, cwd="/")


def body_command(action):
    return ["/bin/bash", "-ec", 'source /opt/ros/humble/setup.bash; source "$1/local_setup.bash"; '
            'exec "$2" "$3" "$4"', "--", str(PREFIX), str(PREFIX / SHARE / "run.sh"), action, str(BODY_CFG)]


def check(site, prepare_audio=False, probe_camera=False):
    check_ep()
    voice = json.loads(VOICE_CFG.read_text())
    body = json.loads(BODY_CFG.read_text())
    judge = validate(site, voice, body)
    run(LAUNCHER, "check", "--config", ROBOT, env={"PATH": "/usr/bin:/bin", "LANG": "C.UTF-8"})
    as_user(BODY, *body_command("check"))
    camera = body.get("camera", {})
    if camera.get("backend") == "snapshot":
        binary = PREFIX / "lib/unitree_go2/left_snapshot"
        require(os.access(binary, os.X_OK), f"Missing snapshot node: {binary}")
        if probe_camera:
            as_user(BODY, *body_command("probe-camera"))
        else:
            print("Snapshot service not probed. Start the camera publisher and one left_snapshot "
                  "node, then run check --probe-camera.", file=sys.stderr)
    else:
        require(not probe_camera, "Set camera.backend to snapshot before probing the camera")
    if body.get("navigation", {}).get("backend") == "pct":
        print("PCT, localization and saved places require on-robot verification.", file=sys.stderr)
    as_user(VOICE, DAEMON, "--check", "--config", VOICE_CFG)
    if managed_asr():
        as_user(VOICE, QWEN_SERVER, "--config", QWEN_CFG, "--prepare" if prepare_audio else "--check")
    as_user(AGENT, *JUDGE_ENV, PYTHON, "-I", "-B", "-m", "omni_agent.plugins.intent", "--check",
            "--model-dir", judge["model_dir"], "--model-id", judge["model_id"], "--engine", judge["engine"],
            "--threads", str(judge["threads"]), "--pad-multiple", str(judge["pad_multiple"]))
    print(f"Intent ready: {judge['model_id']}", flush=True)
    if prepare_audio:
        as_user(VOICE, *VOICE_ENV, DAEMON, "--prepare-audio", "--config", VOICE_CFG)
    else:
        print("Audio models not opened. Use check --prepare-audio to verify them.", file=sys.stderr)
    return body


def probe_planner(site):
    """Opt-in: send one synthetic request, never a microphone transcript, map or image."""
    import httpx
    require("planner" in site, "No planner in the local-only profile")
    model = site["planner"]["model"]
    name = model.get("api_key_env", "LLM_API_KEY")
    key = ""
    for line in ENV_FILE.read_text().splitlines():
        field, _, value = line.partition("=")
        if field.strip() == name:
            key = value.strip().strip("\"'")
    require(key, f"Missing {name}")
    try:
        response = httpx.post(model["base_url"].rstrip("/") + "/chat/completions",
                              headers={"Authorization": f"Bearer {key}"},
                              json={"model": model["model"], "stream": False, "max_tokens": 16,
                                    "messages": [{"role": "user", "content": "Reply with OK"}]},
                              follow_redirects=False, trust_env=False, timeout=30)
        response.raise_for_status()
        choices = response.json().get("choices")
        require(choices and choices[0].get("message", {}).get("content"), "No text in planner response")
    except httpx.HTTPError as exc:
        raise ValueError(f"Planner request failed: {type(exc).__name__}") from None


def units(site, *, direct_camera=False):
    # Only the core may connect to the body and voice buses. Only the planner receives the API key.
    judge_env = [f'Environment="{item}"' for item in JUDGE_ENV]
    voice_env = [f'Environment="{item}"' for item in VOICE_ENV]
    yield "judge", AGENT, [LAUNCHER, "run", "judge"], judge_env, "/run/omni-agent/judge.sock"
    if managed_asr():
        yield ("asr", VOICE, [QWEN_SERVER, "--config", QWEN_CFG],
               [f"Environment=HOME=/var/lib/{VOICE}", "TimeoutStartSec=100s", "KillMode=mixed",
                "PrivateTmp=yes"], None)
        voice_env.append("Environment=no_proxy=127.0.0.1,localhost")
    yield "voice", VOICE, [DAEMON, "--config", VOICE_CFG], ["SupplementaryGroups=audio",
          f"Environment=HOME=/var/lib/{VOICE}", "RuntimeDirectory=voicekit",
          "RuntimeDirectoryMode=0750", "LimitRTPRIO=5", *voice_env], "/run/voicekit/voice.sock"
    body_groups = ["SupplementaryGroups=video"] if direct_camera else []
    yield "body", BODY, body_command("run"), body_groups, "/run/unitree-go2-agent/body.sock"
    yield "core", AGENT, [LAUNCHER, "run", "core"], [f"SupplementaryGroups={VOICE} {BODY}"], None
    if "planner" in site:
        yield ("planner", AGENT, [LAUNCHER, "run", "planner"],
               [f"EnvironmentFile={ENV_FILE}"], "/run/omni-agent/planner.sock")


NAMES = ["planner", "core", "body", "voice", "asr", "judge"]
OPTIONAL = ("planner", "asr")


def service(name):
    return f"go2-agent-{name}.service"


def active(unit):
    return subprocess.run(["systemctl", "is-active", "--quiet", unit]).returncode == 0


TARGET = "go2-agent.target"
PREFLIGHT = service("preflight")
SYSTEMD = Path("/etc/systemd/system")
MARKER = "# Generated by go2-agent. Use systemctl edit for local overrides.\n"
STANDALONE = ("voicekit.service", "omni-agent.target", "omni-agent-core.service",
              "omni-agent-judge.service", "omni-agent-planner.service")


def unit_files(site, body):
    """Generate the selected topology. No user-supplied strings become unit directives."""
    direct = bool(body.get("camera", {}).get("direct"))
    files = {}
    selected = list(units(site, direct_camera=direct))
    local_asr = any(name == "asr" for name, *_ in selected)
    for name, user, command, properties, sock in selected:
        after = [PREFLIGHT]
        requires = [PREFLIGHT]
        if name in ("voice", "core") and local_asr:
            after.append(service("asr"))
            requires.append(service("asr"))
        if name == "core":
            after.extend(service(n) for n in ("judge", "voice", "body"))
        elif name == "planner":
            after.append(service("core"))
        lines = [
            "[Unit]", f"Description=Go2 Agent {name}", f"PartOf={TARGET}",
            "Requires=" + " ".join(requires), "After=" + " ".join(after),
            "StartLimitIntervalSec=60", "StartLimitBurst=5", "",
            "[Service]", "Type=notify" if name == "asr" else "Type=exec", f"User={user}", f"Group={user}",
            f"WorkingDirectory=/var/lib/{user}", "Environment=PYTHONDONTWRITEBYTECODE=1",
            "NoNewPrivileges=yes", "ProtectSystem=full", "CPUAffinity=6 7",
            "Restart=on-failure", "RestartSec=2s", *properties,
            # ':' keeps systemd from substituting the positional parameters in body_command.
            "ExecStart=:" + shlex.join(map(str, command)),
        ]
        if sock:
            lines += ["TimeoutStartSec=90s",
                      f"ExecStartPost=/bin/sh -ec 'until test -S {sock}; do sleep 0.25; done'"]
        files[service(name)] = MARKER + "\n".join(lines) + "\n"
    files[TARGET] = (MARKER + "[Unit]\nDescription=Go2 Agent interaction services\n"
                     f"Requires={PREFLIGHT}\nWants={' '.join(files)}\n\n"
                     "[Install]\nWantedBy=multi-user.target\n")
    files[PREFLIGHT] = (MARKER + "[Unit]\nDescription=Check Go2 Agent before starting\n"
                        f"PartOf={TARGET}\nAfter={' '.join(STANDALONE)}\n\n"
                        "[Service]\nType=oneshot\nRemainAfterExit=yes\nCPUAffinity=6 7\n"
                        "TimeoutStartSec=300s\n"
                        f"ExecStart={PREFIX}/bin/go2-agent preflight\n")
    return files


def check_unit_ownership(names):
    for name in names:
        path = SYSTEMD / name
        if os.path.lexists(path):
            require(not path.is_symlink() and path.is_file() and path.read_text().startswith(MARKER),
                    f"Refusing to replace {path}")


def publish(files):
    """Keep site customizations in drop-ins. Refuse unrelated units and symlinks."""
    stale = {service(name) for name in OPTIONAL} - files.keys()
    check_unit_ownership(files.keys() | stale)
    with TemporaryDirectory(dir=SYSTEMD) as tmp:
        for name, data in files.items():
            staged = Path(tmp) / name
            staged.write_text(data)
            staged.chmod(0o644)
            staged.replace(SYSTEMD / name)
    for name in stale:
        (SYSTEMD / name).unlink(missing_ok=True)
    run("systemctl", "daemon-reload")


def require_current(site, body):
    for name, data in unit_files(site, body).items():
        path = SYSTEMD / name
        require(path.is_file() and not path.is_symlink() and path.read_text() == data,
                f"Stale {name}. Stop and start go2-agent to refresh the selected services.")


def check_conflicts():
    for unit in STANDALONE:
        require(not active(unit), f"Already running: {unit}")


def preflight(site):
    """Also runs on boot. A failed check prevents all interaction services from starting."""
    check_conflicts()
    body = check(site, prepare_audio=True)
    require_current(site, body)
    for *_, sock in units(site):
        if sock:
            require(not os.path.lexists(sock), f"Socket already exists: {sock}")
    run("install", "-d", "-o", AGENT, "-g", AGENT, "-m", "0750", "/run/omni-agent")
    run("systemd-tmpfiles", "--create", PREFIX / SHARE / "config/tmpfiles.d/unitree-go2-agent.conf")


def start(site, *, enable=False):
    require(Path("/run/systemd/system").is_dir(), "systemd is required to manage services")
    check_conflicts()
    running = active(TARGET)
    require(enable or not running, f"Already running: {TARGET}")
    if not running:
        for unit in [PREFLIGHT, *(service(n) for n in NAMES)]:
            require(not active(unit), f"Already running: {unit}")
    if enable and not running:
        body = check(site, prepare_audio=True)
    else:
        # The preflight unit opens the models on start. Don't reload them on a live system.
        check_ep()
        body = json.loads(BODY_CFG.read_text())
        validate(site, json.loads(VOICE_CFG.read_text()), body)
    if running:
        require_current(site, body)
        require(all(active(service(n)) for n, *_ in units(site)), "Some Go2 Agent services are down")
    else:
        publish(unit_files(site, body))
    if enable:
        run("systemctl", "enable", TARGET)
        return
    try:
        run("systemctl", "start", TARGET)
        require(all(active(service(n)) for n, *_ in units(site)), "A service failed during startup")
    except BaseException:
        subprocess.run(["systemctl", "stop", TARGET])
        raise


def require_stopped():
    managed = [TARGET, PREFLIGHT, *(service(n) for n in NAMES)]
    if os.path.lexists(SYSTEMD / TARGET):
        check_unit_ownership(managed)
    names = [*managed, *STANDALONE]
    result = subprocess.run(["systemctl", "show", "--property=ActiveState", "--value", *names],
                            capture_output=True, text=True, check=True, timeout=10)
    states = result.stdout.split()
    require(len(states) == len(names), "Could not verify the interaction service states")
    for name, state in zip(names, states):
        require(state in ("inactive", "failed"), f"Stop {name} before changing models ({state})")


def refresh_units():
    # Keep an enabled target consistent on the next boot. Don't install units before first start.
    if os.path.lexists(SYSTEMD / TARGET):
        publish(unit_files(toml(ROBOT), json.loads(BODY_CFG.read_text())))


def model_command(args, settings):
    action = args.operation
    with settings.lock(write=action != "list", recovery=action == "rollback"):
        if action == "discard":
            settings.pending.unlink(missing_ok=True)
            print("Pending model changes discarded.")
        elif action in ("apply", "rollback"):
            settings.switch(action, require_stopped, lambda: check(toml(ROBOT), prepare_audio=True), refresh_units)
            print("Configuration restored." if action == "rollback" else "Model settings applied.")
            print("Services remain stopped. Use go2-agent start when ready.")
        else:
            kit = models.VoiceKit(PREFIX / "bin/voicekit-cli")
            live = settings.read()
            staged = settings.load(settings.pending, live) if settings.pending.exists() else None
            if action == "list":
                models.show(args.module, live, staged, kit)
            else:
                candidate = staged or live.copy()
                models.stage(candidate, args, kit, QWEN_SERVER)
                if args.module == "asr" and candidate["qwen"] is not None:
                    check_asr_runtime(json.loads(candidate["qwen"]))
                settings.save(settings.pending, live, candidate)
                if args.module == "planner" and args.base_url:
                    print("Check the new planner address before applying. It will receive the configured API key.")
                print("Staged. Review with models list or cancel with models discard.")
                print("Run models apply with interaction services stopped.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    models.add_arguments(commands.add_parser("models", help="inspect and change the installed device models"))
    stage = commands.add_parser("prepare")
    stage.add_argument("--policies", type=Path, required=True)
    stage.add_argument("--navigation-models", type=Path)
    commands.add_parser("upgrade", help="replace a stopped installation from this SDK rootfs, keeping site settings")
    installer = commands.add_parser("install")
    installer.add_argument("--fast-only", action="store_true", help="local commands without a planner, map or camera")
    installer.add_argument("--asr", choices=("sensevoice", "qwen3-asr"), default="sensevoice",
                           help="first install only, qwen3-asr uses a local llama-server")
    installer.add_argument("--backend", choices=("smt", "gguf"), help="local Qwen3-ASR audio backend (default smt)")
    checker = commands.add_parser("check")
    checker.add_argument("--prepare-audio", action="store_true", help="download and open local speech models")
    checker.add_argument("--probe-camera", action="store_true",
                           help="request and decode one new JPEG from the configured ROS service without saving it")
    checker.add_argument("--probe-planner", action="store_true",
                           help="send one synthetic request to the configured model")
    commands.add_parser("enable", help="check and enable on boot, without starting now")
    commands.add_parser("disable", help="disable on boot, without stopping running services")
    commands.add_parser("preflight", help="systemd pre-start checks")
    for command in ("start", "stop", "status"):
        commands.add_parser(command)
    args = parser.parse_args()
    if args.action == "prepare":
        prepare(args.policies, args.navigation_models)
        return
    if args.action == "status":
        enabled = subprocess.run(["systemctl", "is-enabled", "--quiet", TARGET]).returncode == 0
        print("on boot", "enabled" if enabled else "disabled")
        for name in NAMES:
            if name == "asr" and not managed_asr() and not (SYSTEMD / service(name)).exists():
                continue
            print(name, "active" if active(service(name)) else "inactive")
        return
    require(os.geteuid() == 0, "Run as root")
    settings = models.Settings(BODY_CFG.parent, VOICE_CFG, QWEN_CFG, ROBOT)
    if args.action == "models":
        model_command(args, settings)
    elif args.action == "upgrade":
        with settings.lock(write=True):
            upgrade(settings)
    elif args.action == "install":
        install(args.fast_only, qwen=args.asr == "qwen3-asr", backend=args.backend)
    elif args.action in ("stop", "disable"):
        require((SYSTEMD / TARGET).read_text().startswith(MARKER), f"Not managed by go2-agent: {TARGET}")
        run("systemctl", args.action, TARGET)
    elif args.action == "preflight":
        with settings.lock():
            preflight(toml(ROBOT))
    elif args.action == "check":
        if args.probe_planner and Path(sys.prefix) != PYTHON.parent.parent:
            # Probe using the same HTTP dependencies as the planner.
            os.execv(PYTHON, [str(PYTHON), "-I", "-B", __file__, *sys.argv[1:]])
        with settings.lock():
            site = toml(ROBOT)
            check(site, args.prepare_audio, args.probe_camera)
            if args.probe_planner:
                probe_planner(site)
                print("Planner endpoint replied to the test request.")
            elif "planner" in site:
                print("Planner endpoint not tested. Use check --probe-planner.", file=sys.stderr)
    else:
        with settings.lock():
            start(toml(ROBOT), enable=args.action == "enable")


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f"go2-agent: {exc}")
