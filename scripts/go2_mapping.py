# SPDX-License-Identifier: Apache-2.0
"""Backend boundary for GitHub ros2_spacemit_vslam. No robot mode changes."""

import hashlib
import json
import math
import os
import re
import secrets
import shutil
import signal
import subprocess as sp
import tempfile
import threading
import time
from contextlib import ExitStack
from pathlib import Path


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, obj):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(obj, ensure_ascii=False, indent=2))
    temporary.replace(path)


class SiteMaps:
    def __init__(self, root, sdk, cfg):
        self.root = Path(root)
        self.maps = self.root / "maps"
        self.sessions = self.root / "recordings"
        self.prefix = Path(cfg.get("mapping_sdk", sdk))
        self.config = self.root / "config"
        self.sdk = Path(sdk)
        self.las2 = self.sdk / "models/vision/LAS2_M_288x384.fp16.onnx"
        self.cfg = cfg

    @property
    def camera(self):
        if not self.cfg.get("camera"):
            raise ValueError("未配置双目相机")
        return self.config / self.cfg["camera"]

    @property
    def calib(self):
        if not self.cfg.get("calibration"):
            raise ValueError("未配置双目标定")
        return self.config / self.cfg["calibration"]

    def site(self, key):
        if not isinstance(key, str) or not re.fullmatch(r"[a-zA-Z0-9_-]{1,72}", key):
            raise ValueError("无效地图编号")
        path = self.maps / key
        if path.is_symlink() or not path.is_dir():
            raise ValueError("地图不存在")
        return path

    def cloud(self, key):
        site = self.site(key)
        return site / (
            "planning/map.pcd"
            if (site / "map_from_visual_map.json").is_file()
            else "display/cloud.pcd"
        )

    @staticmethod
    def read_camera(path):
        config = json.loads((path / "camera.json").read_text())
        if not isinstance(config, dict) or not isinstance(
            config.get("buffers", {}), dict
        ):
            raise ValueError("地图相机配置无效")
        return config

    @classmethod
    def restore_live_buffers(cls, path, capture):
        # Offline replay increases max_exported_pairs to its in-flight limit.
        # Navigation needs a free decoder slot to retire each exported pair.
        camera = path / "camera.json"
        if camera.is_symlink() or not camera.is_file():
            raise ValueError("地图缺少相机配置")
        recorded = cls.read_camera(capture)
        config = cls.read_camera(path)
        limit = recorded.get("buffers", {}).get("max_exported_pairs", 6)
        config.setdefault("buffers", {})["max_exported_pairs"] = limit
        write_json(camera, config)

    def check_output(self, path):
        for name in (
            "visual/map.bin",
            "planning/map.pcd",
            "planning/nav_map.npz",
            "planning/pct.yaml",
            "camera.json",
            "calibration.yaml",
            "map_from_visual_map.json",
        ):
            f = path / name
            if (
                not f.is_file()
                or not f.stat().st_size
                or not f.resolve().is_relative_to(path.resolve())
            ):
                raise ValueError("地图文件不完整 · " + name)
        if file_hash(path / "calibration.yaml") != file_hash(self.calib):
            raise ValueError("地图与当前相机标定不匹配")
        buffers = self.read_camera(path).get("buffers", {})
        slots = int(buffers.get("decoder_buffer_count", 0)) or 12
        if not 0 < int(buffers.get("max_exported_pairs", 6)) < slots:
            raise ValueError("相机解码缓冲区不足，无法启动导航")
        info = json.loads((path / "map_from_visual_map.json").read_text())
        matrix = info["map_from_visual_map"]
        if (
            len(matrix) != 4
            or any(len(row) != 4 or not all(map(math.isfinite, row)) for row in matrix)
            or matrix[-1] != [0, 0, 0, 1]
            or int(info["mapping"]["traversable_cells"]) <= 0
        ):
            raise ValueError("坐标变换无效或缺少可通行区域")
        return info["mapping"]

    def inspect(self, key):
        path = self.site(key)
        meta = path / "web.json"
        spec = json.loads(meta.read_text()) if meta.is_file() else {}
        vis = path / "visual"
        manifest = vis / "manifest.json"
        info = json.loads(manifest.read_text()) if manifest.is_file() else {}
        if not isinstance(info, dict) or not isinstance(spec, dict):
            raise TypeError("地图元数据无效")
        builtin = (self.cfg.get("sites") or {}).get(key, {})
        if (path / "map_from_visual_map.json").exists() or spec.get(
            "backend"
        ) == "offline-pgo":
            try:
                stats = self.check_output(path)
                status = "可导航"
            except (ValueError, KeyError, TypeError, OSError) as exc:
                stats = {}
                status = "校验失败 · " + str(exc)[:70]
            return {
                "key": key,
                "name": spec.get("name", key),
                "map_id": key,
                "ready": bool(stats),
                "status": status,
                "poses": stats.get("fused", 0),
                "offline": True,
            }
        valid = (
            builtin.get("aligned") is True
            and info.get("calibration_sha256", spec.get("calibration"))
            == file_hash(self.calib)
            and info.get("source", key) == builtin.get("id")
            and (vis / builtin.get("visual", "map.bin")).is_file()
            and (path / "planning/nav_map.npz").is_file()
            and (path / "display/cloud.pcd").is_file()
        )
        return {
            "key": key,
            "name": spec.get("name", builtin.get("name", key)),
            "map_id": info.get("source", key),
            "ready": valid,
            "status": "可导航" if valid else spec.get("status", "待校验"),
            "poses": spec.get("poses", 0),
        }

    def list(self):
        result = []
        try:
            directories = sorted(self.maps.iterdir(), reverse=True)
        except FileNotFoundError:
            return []
        except OSError as exc:
            print("无法读取地图目录", exc, flush=True)
            return []
        for p in directories:
            if not p.is_dir() or p.is_symlink():
                continue
            try:
                result.append(self.inspect(p.name))
            except (OSError, ValueError, TypeError):
                continue
        if self.sessions.is_dir():
            for job in sorted(self.sessions.glob("scan_*"), reverse=True):
                if (self.maps / job.name).exists() or job.is_symlink():
                    continue
                try:
                    spec = self.session(job.name)
                    result.append(
                        {
                            "key": job.name,
                            "name": spec["name"],
                            "ready": False,
                            "map_id": job.name,
                            "status": spec.get("status", "录制中断"),
                            "poses": 0,
                            "recording": True,
                            "retry": any(
                                (job / f).is_file()
                                for f in ("source.mp4", "capture/camera0.mkv")
                            ),
                        }
                    )
                except (ValueError, KeyError, TypeError, OSError):
                    continue
        return result

    def session(self, key):
        if not isinstance(key, str) or not re.fullmatch(
            r"scan_[0-9]{8}_[0-9]{6}_[0-9a-f]{6}", key
        ):
            raise ValueError("录像编号无效")
        job = self.sessions / key
        if job.is_symlink() or (self.maps / key).exists():
            raise ValueError("该任务已结束或路径无效")
        return json.loads((job / "web.json").read_text())

    def capture(self):
        return [
            f"camera_config_file:={self.camera}",
            "left_eye_side:=config",
            f"calibration_file:={self.calib}",
            f"imu_calibration_file:={self.calib}",
            f"model_path:={self.las2}",
        ]

    def navigation(self, key, agent):
        info = self.inspect(key)
        if not info["ready"]:
            raise ValueError("视觉图、标定或配套规划图未通过检查")
        site = self.site(key)
        spec = self.cfg.get("sites", {}).get(key, {})
        args = [
            "ros2",
            "launch",
            "bringup",
            "navigation_launch.py",
            # On K3 the last LAS2/OpenCL resources can take over 30 s to drain.
            "sigterm_timeout:=50",
            "sigkill_timeout:=10",
            "source:=live",
            "profile:=saved_map",
            "go2_cpu_affinity:=true",
            "enable_screen:=false",
            "cmd_vel_topic:="
            + ("/navigation/cmd_vel" if agent else "/go2/web_nav/velocity"),
            "map_goal_topic:="
            + ("/move_base_simple/goal" if agent else "/go2/web_nav/goal"),
            f"bridge_config:={self.config}/stereo_navigation.yaml",
            "body_height:=" + str(self.cfg["body_height"]),
        ]
        if info.get("offline"):
            return self.command([*args, f"site_directory:={site}", *self.models()])
        args += [
            *self.capture(),
            f"visual_map_directory:={site}/visual",
            "visual_map_is_planning_map:=true",
            f"tomogram_file:={site}/planning/nav_map.npz",
        ]
        if (site / "planning/pct.yaml").exists():
            args.append(f"pct_config_file:={site}/planning/pct.yaml")
        if spec.get("features") == "aliked":
            models = self.cfg["models"]
            args += [
                f"cosplace_config_file:={models}/cosplace/cosplace.yaml",
                f"cosplace_model_file:={models}/cosplace/cosplace_resnet50_512.q.onnx",
                f"aliked_manifest_file:={self.config}/aliked_manifest.json",
            ]
        return args

    def models(self):
        models = Path(self.cfg.get("mapping_models") or self.cfg["models"])
        return [
            f"model_path:={models}/LAS2_M_288x384.fp16.onnx",
            f"aliked_manifest_file:={models}/aliked/aliked_manifest.json",
        ]

    def command(self, args):
        # A separate SDK prefix keeps the legacy navigation and Agent ABI intact.
        return [
            "env",
            "-i",
            "PATH=/usr/local/bin:/usr/bin:/bin",
            "LANG=C.UTF-8",
            *[
                f"{k}={os.environ[k]}"
                for k in (
                    "HOME",
                    "ROS_DOMAIN_ID",
                    "ROS_LOG_DIR",
                    "RMW_IMPLEMENTATION",
                    "FASTDDS_BUILTIN_TRANSPORTS",
                    "ROS_LOCALHOST_ONLY",
                )
                if k in os.environ
            ],
            "OPENBLAS_NUM_THREADS=1",
            "OMP_NUM_THREADS=1",
            "PYTHONUNBUFFERED=1",
            "PYTHONDONTWRITEBYTECODE=1",
            f"SPACEMIT_ROBOT_SDK_PREFIX={self.prefix}",
            f"MPP_PLUGIN_DIR={self.prefix}/lib",
            "bash",
            "-ec",
            'source /opt/ros/humble/setup.bash; source "$SPACEMIT_ROBOT_SDK_PREFIX/local_setup.bash"; exec "$@"',
            "go2-map",
            *args,
        ]

    def preflight(self, *, recording=False):
        self.maps.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.sessions.mkdir(mode=0o700, parents=True, exist_ok=True)
        if recording:
            if shutil.disk_usage(self.root).free < 3 * 1024**3:
                raise ValueError("录制前请至少留出 3 GiB 空间")
            if not (self.sdk / "share/bringup/launch/vio_record_launch.py").is_file():
                raise ValueError("未安装双目录制程序")
            return
        for f in (
            "lib/bringup/run_offline_pgo_mapping.sh",
            "lib/libstereo_matching_runtime.so",
            "lib/vio/build_localization_map",
            "lib/pct_global_planner/pct_generate_tomogram",
            "share/bringup/launch/offline_pgo_mapping_launch.py",
            "local_setup.bash",
        ):
            if not (self.prefix / f).is_file():
                raise ValueError("请更新建图 SDK · " + f)
        if not shutil.which("ffmpeg"):
            raise ValueError("缺少 ffmpeg")
        for option in self.models():
            if not Path(option.split(":=", 1)[1]).is_file():
                raise ValueError("缺少建图模型或配置 · " + option.split(":=", 1)[0])

    def begin(self, name):
        self.preflight(recording=True)
        if not isinstance(name, str) or not re.fullmatch(
            r"[\w .-]{1,32}", name.strip()
        ):
            raise ValueError("地图名称限 1–32 字，请使用中文、字母或数字")
        if any(m["name"] == name.strip() for m in self.list()):
            raise ValueError("请使用不同的地图名称")
        key = time.strftime("scan_%Y%m%d_%H%M%S_") + secrets.token_hex(3)
        job = self.sessions / key
        job.mkdir(mode=0o700)
        write_json(
            job / "web.json",
            {
                "name": name.strip(),
                "backend": "offline-pgo",
                "calibration": file_hash(self.calib),
                "status": "正在录制",
            },
        )
        # Keep live tracking for operator feedback. All dense fusion happens offline.
        return job, [
            "taskset",
            "-c",
            self.cfg.get("capture_cpus", "0-2,4-5"),
            "ros2",
            "launch",
            "bringup",
            "vio_record_launch.py",
            f"session_directory:={job}/capture",
            *self.capture(),
            "enable_screen:=false",
            "enable_las2:=false",
            "enable_vio:=true",
            "record_vio:=false",
        ]


class OfflineMap:
    """One asynchronous offline build. Only publish a verified site after normal exit."""

    def __init__(self, maps, job):
        self.maps = maps
        self.job = job
        self.meta = maps.session(job.name)
        self.cancel = threading.Event()
        self.started = time.monotonic()
        self.phase = "检查录像"
        self.count = None
        self.instances = 8
        self.done = False
        self.error = ""
        self.diagnostic = ""
        self.ready = False

    def state(self):
        return {
            "name": self.meta["name"],
            "key": self.job.name,
            "stage": self.phase,
            "finalizing": self.ready,
            "count": self.count,
            "unit": "实例" if self.phase == "深度预热" else "帧",
            "elapsed": int(time.monotonic() - self.started),
            "cancelling": self.cancel.is_set(),
        }

    def progress(self, message):
        if self.phase in ("轨迹优化", "深度融合"):
            n, total = message.get("acknowledged"), message.get("total_targets")
            if type(n) is int and type(total) is int and 0 <= n <= total and total:
                self.count = [n, total]

    def line(self, text):
        m = re.search(r"CosPlace\+ALIKED (\d+)/(\d+)", text)
        warmup = re.search(r"LAS2 warmup: instance=(\d+)", text)
        if warmup:
            self.phase, self.count = "深度预热", [int(warmup[1]) + 1, self.instances]
        elif m:
            self.phase = "视觉建库"
            self.count = list(map(int, m.groups()))
        elif "SLAM: " in text and "exposures" in text:
            self.phase, self.count = "轨迹优化", None
        elif "Depth fusion:" in text:
            self.phase, self.count = "深度预热", None
        elif "LAS2 ready:" in text:
            self.phase, self.count = "深度融合", None
        elif "pct_generate_tomogram" in text:
            self.phase, self.count = "生成规划图", None
        elif "Navigation site ready:" in text:
            self.ready = True
            self.phase, self.count = "地图已生成，正在释放资源", None
        if "cannot allocate memory in static TLS block" in text:
            self.diagnostic = "VIO 加载推理库失败，请检查建图 SDK"
        elif "Not enough available AI cores" in text:
            self.diagnostic = "推理核不足，请结束其他推理任务再试"
        elif (
            not self.diagnostic
            and "process has died" not in text
            and any(
                w in text
                for w in (
                    "Error:",
                    "ERROR]",
                    "Cannot build",
                    "No space left",
                )
            )
        ):
            self.diagnostic = re.sub(r"\x1b\[[0-9;]*m", "", text).strip()[-140:]

    def execute(self, args):
        if self.cancel.is_set():
            raise ValueError("已取消")
        self.diagnostic = ""
        log = self.job / "build.log"
        with ExitStack() as stack:
            out = stack.enter_context(log.open("wb"))
            reader = stack.enter_context(log.open("r", errors="replace"))
            proc = stack.enter_context(
                sp.Popen(
                    args,
                    stdout=out,
                    stderr=sp.STDOUT,
                    stdin=sp.DEVNULL,
                    start_new_session=True,
                )
            )
            while proc.poll() is None:
                if (
                    self.cancel.wait(0.4)
                    or shutil.disk_usage(self.job).free < 512 * 1024**2
                ):
                    for sig, delay in (
                        (signal.SIGINT, 12),
                        (signal.SIGTERM, 5),
                        (signal.SIGKILL, 3),
                    ):
                        try:
                            os.killpg(proc.pid, sig)
                            proc.wait(timeout=delay)
                            break
                        except ProcessLookupError:
                            break
                        except sp.TimeoutExpired:
                            continue
                    raise ValueError("取消" if self.cancel.is_set() else "磁盘空间不足")
                for line in reader:
                    self.line(line)
            for line in reader:
                self.line(line)
            if proc.returncode:
                raise ValueError(
                    self.diagnostic
                    or f"{self.phase}退出 {proc.returncode}，请查看 build.log"
                )

    def run(self):
        dest = self.maps.maps / self.job.name
        staging = None
        capture = self.job / "capture"
        video = self.job / "source.mp4"
        part = self.job / "converting.mp4"
        try:
            self.maps.preflight()
            if file_hash(capture / "calibration.yaml") != file_hash(self.maps.calib):
                raise ValueError("录像标定与本机不一致")
            if not video.is_file():
                self.phase = "保存原始录像"
                raw = capture / "camera0.mkv"
                if (
                    not raw.stat().st_size
                    or shutil.disk_usage(self.job).free
                    < raw.stat().st_size + 2 * 1024**3
                ):
                    raise ValueError("录像为空或换封装空间不足")
                self.execute(
                    [
                        "ffmpeg",
                        "-y",
                        "-v",
                        "error",
                        "-xerror",
                        "-i",
                        str(raw),
                        "-map",
                        "0:v:0",
                        "-c:v",
                        "copy",
                        "-an",
                        "-video_track_timescale",
                        "1000000",
                        str(part),
                    ]
                )
                if not part.stat().st_size:
                    raise ValueError("录像无有效图像")
                part.replace(video)
            if shutil.disk_usage(self.job).free < 2 * 1024**3:
                raise ValueError("剩余空间不足 2 GiB")
            self.phase = "解析录像与 IMU"
            # The mapper expects a new site path. Keep only this attempt's scratch
            # files under the temporary parent, outside the reusable capture.
            staging = tempfile.TemporaryDirectory(prefix="output_", dir=self.job)
            tmp = Path(staging.name) / "site"
            self.execute(
                self.maps.command(
                    [
                        "taskset",
                        "-c",
                        self.maps.cfg.get("mapping_cpus", "0-2,4-7"),
                        "ros2",
                        "run",
                        "bringup",
                        "run_offline_pgo_mapping.sh",
                        str(video),
                        str(tmp),
                        f"camera_config_file:={capture}/camera.json",
                        "left_eye_side:=config",
                        f"las2_instance_count:={self.instances}",
                        f"calibration_file:={capture}/calibration.yaml",
                        f"imu_calibration_file:={capture}/calibration.yaml",
                        *self.maps.models(),
                        # The ROS VIO component loads the embedded EP too late for its
                        # static TLS. Match the Go2 localization worker on CPU10,
                        # without changing LAS2, the live camera or the Agent.
                        "--launch-prefix",
                        (
                            "env SPACEMIT_EP_INTRA_THREAD_NUM=1 SPACEMIT_EP_INTRA_THREAD_AFFINITY=10 "
                            f"LD_PRELOAD={self.maps.prefix}/lib/libstereo_matching_runtime.so"
                        ),
                        "--launch-prefix-filter",
                        "vio_node",
                    ]
                )
            )
            if not self.ready or self.cancel.is_set():
                raise ValueError("未收到地图完成信号")
            self.maps.restore_live_buffers(tmp, capture)
            stats = self.maps.check_output(tmp)
            self.meta.update(status="可导航", poses=stats["fused"])
            write_json(tmp / "web.json", self.meta)
            if self.cancel.is_set():
                raise ValueError("取消")
            if dest.exists():
                raise ValueError("同名地图已存在")
            tmp.rename(dest)
            self.error = ""
        except (
            OSError,
            ValueError,
            TypeError,
            KeyError,
            sp.SubprocessError,
            RuntimeError,
        ) as exc:
            self.error = (
                "已取消建图，录像已保留"
                if self.cancel.is_set()
                else f"建图失败 · {self.phase} · {exc}"
            )
            self.meta.update(status=self.error[:190])
            print(self.error, flush=True)
        finally:
            try:
                if staging is not None:
                    try:
                        staging.cleanup()
                    except OSError as exc:
                        print("清理建图临时输出失败", exc, flush=True)
                part.unlink(missing_ok=True)
                write_json(self.job / "web.json", self.meta)
            finally:
                self.done = True
