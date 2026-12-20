"""相机所有者（导航栈）没在跑时，自己开相机取一张（omni-agent ADR-0003 第 5 条）。

相机归导航栈：它在跑的时候 runtime 不碰设备，照旧从它发的帧里取（snapshot.py）。它没在跑时没有帧可取，
`DirectCamera` 开相机取一帧就关：开 → 取 1 帧 → 裁成导航左目那个视角、缩小、编 JPEG → 关。单次取图约需
1.9–2.0 s（时间花在起 UVC 的视频流上，一帧本身 33 ms）；不留着不关，留着导航就起不来了。
`OwnerSwitchCamera` 按所有者在不在跑选来源，两个来源是同一个视角。

不抢所有者的相机，靠三样：
- 开之前问 systemd：所有者的单元（`camera.owner_unit`，例如 navigation.service）不是 inactive / failed 就不开；
  问不到也不开。
- 开着的这一两秒拿着一个文件锁（`camera.direct.lock`）。起导航的脚本先拿这个锁再起导航（newdog 的 navup.sh），
  所以经脚本起导航时两边不会同时开。
- 所有者已经在出流时设备是忙的，这里开不了，照实报。
剩下的风险：有人不经脚本手动起导航、正好撞上这一两秒，导航的相机可能打不开，要重起一次导航。

取帧用 ffmpeg 一条命令（V4L2 输入 → crop → scale → mjpeg 到标准输出）：runtime 的虚拟环境里没有图像库，
相机出的是左右目拼在一起的 MJPEG，要解码才能裁。时刻填 ffmpeg 交回图的那一刻（本机单调时钟），比曝光晚，
晚多少没标定（解码、缩放、编码都在里面）。
"""

from __future__ import annotations

import contextlib
import fcntl
import logging
import os
import shutil
import subprocess
import time
from typing import Any, Callable, Iterator, Optional

from .backend import CameraUnavailable, Frame, View

log = logging.getLogger(__name__)

OWNER_ASK_TIMEOUT_S = 1.0      # 问 systemd 的时限；问不到按在跑算
OWNER_IDLE = ("inactive", "failed")
OWNER_CACHE_S = 0.5            # 选来源时问到的结果用这么久（一次取图先问能不能用、再取，不问两遍）
OWNED_TIMEOUT_S = 1.3          # 给所有者那一路（快照节点）的时限：它等新帧最多 650 ms，卡住了不占满直取的总时限
EXIT_MARGIN_S = 0.1            # 时限里留给杀掉 ffmpeg、放设备的余量
VIEWS = (View("front", "前方"),)


def owner_problem(unit: str, run: Callable[..., Any] = subprocess.run) -> Optional[str]:
    """所有者的 systemd 单元在跑（或者问不到）时回原因，这时不能开相机；没在跑回 None。"""
    try:
        out = run(["systemctl", "show", "--property=ActiveState", "--value", unit], capture_output=True, text=True,
                  timeout=OWNER_ASK_TIMEOUT_S)
    except (OSError, subprocess.SubprocessError) as e:
        return f"问不到 {unit} 在不在跑（{e}），不开相机"
    state = str(out.stdout or "").strip()
    if out.returncode != 0 or not state:
        return f"问不到 {unit} 在不在跑（systemctl 退出码 {out.returncode}），不开相机"
    if state in OWNER_IDLE:
        return None
    return f"{unit} 在跑（{state}），相机归它"


def ffmpeg_command(spec: Any) -> list[str]:
    """开相机取 1 帧、裁、缩、编成 JPEG 写到标准输出。spec：config.py 的 Direct。"""
    x, y, width, height = spec.crop
    out_w, out_h = spec.output
    return ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "v4l2", "-input_format", spec.input_format,
            "-video_size", f"{spec.width}x{spec.height}", "-framerate", str(spec.fps), "-i", spec.device,
            "-frames:v", "1", "-vf", f"crop={width}:{height}:{x}:{y},scale={out_w}:{out_h}",
            "-q:v", "4", "-f", "mjpeg", "-"]


def _failure(stderr: bytes, code: int, device: str) -> str:
    text = stderr.decode("utf-8", "replace")
    if "Device or resource busy" in text:
        return f"相机设备 {device} 被别的进程占着（导航在用？）"
    if "Permission denied" in text:
        return f"runtime 的用户打不开相机设备 {device}：要在 video 组里"
    if "No such file or directory" in text or "No such device" in text:
        return f"相机设备 {device} 不在"
    last = [line.strip() for line in text.splitlines() if line.strip()][-1:]
    return f"ffmpeg 没取到图（退出码 {code}）：{last[0][:160] if last else '没有输出'}"


class DirectCamera:
    name = "direct"

    def __init__(self, spec: Any, owner_unit: str, *, run: Callable[..., Any] = subprocess.run,
                 clock: Callable[[], float] = time.monotonic, clock_ns: Callable[[], int] = time.monotonic_ns) -> None:
        """spec：config.py 的 Direct（设备、输入格式、裁哪一块、出多大、锁文件）；owner_unit：相机所有者的单元。"""
        self.spec, self.owner_unit = spec, owner_unit
        self.run, self.clock, self.clock_ns = run, clock, clock_ns

    def views(self) -> list[View]:
        return list(VIEWS)

    def unavailable_reason(self) -> Optional[str]:
        if shutil.which("ffmpeg") is None:
            return "没有 ffmpeg，导航没在跑时取不了图"
        if not os.path.exists(self.spec.device):
            return f"相机设备 {self.spec.device} 不在"
        return None

    @contextlib.contextmanager
    def _hold(self) -> Iterator[None]:
        """拿着锁文件：起导航的脚本拿着它时不开相机。只读打开就能锁，文件是谁建的都行。"""
        try:
            fd = os.open(self.spec.lock, os.O_RDONLY | os.O_CREAT, 0o644)
        except OSError as e:
            raise CameraUnavailable(f"相机的锁文件 {self.spec.lock} 打不开：{e}") from None
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                raise CameraUnavailable("导航正在起（起导航的脚本拿着相机的锁），相机让给它") from None
            yield
        finally:
            os.close(fd)   # 关了锁就放了

    def capture(self, view_id: str, timeout_s: float) -> Frame:
        started = self.clock()
        with self._hold():
            problem = owner_problem(self.owner_unit, self.run)   # 拿到锁以后再问：起导航的脚本这时已经起完或还没开始
            if problem is not None:
                raise CameraUnavailable(problem)
            left = timeout_s - (self.clock() - started) - EXIT_MARGIN_S
            if left <= 0:
                raise CameraUnavailable(f"取图的时限（{timeout_s:.2f} s）不够开一次相机")
            try:
                out = self.run(
                    ffmpeg_command(self.spec), capture_output=True, timeout=left
                )  # 超时会杀掉它，设备随之放开
            except subprocess.TimeoutExpired:
                raise CameraUnavailable(f"开相机取一张 {left:.2f} s 内没取完") from None
            except OSError as e:
                raise CameraUnavailable(f"起不了 ffmpeg：{e}") from None
            stamp = self.clock_ns()
        if out.returncode != 0:
            raise CameraUnavailable(_failure(out.stderr or b"", out.returncode, self.spec.device))
        if not out.stdout:
            raise CameraUnavailable("ffmpeg 没交出图")
        log.info("%s 没在跑，自己开相机取了一张（%.2f s，%d 字节）", self.owner_unit, self.clock() - started,
                 len(out.stdout))
        return Frame(bytes(out.stdout), stamp, "monotonic")

    def close(self) -> None:
        pass


class OwnerSwitchCamera:
    """相机所有者在跑：从它发的帧里取（owned，快照节点）；没在跑：自己开相机取一张（direct）。"""

    def __init__(self, owned: Any, direct: Any, owner: Callable[[], Optional[str]],
                 clock: Callable[[], float] = time.monotonic) -> None:
        """owner()：所有者在跑（或问不到）回原因，没在跑回 None（owner_problem）。"""
        self.owned, self.direct, self.owner, self.clock = owned, direct, owner, clock
        self.name = f"{owned.name}+{direct.name}"
        ids = [v.view_id for v in owned.views()]
        if ids != [v.view_id for v in direct.views()]:
            raise ValueError("相机的两个来源视角不一样")
        self._picked: tuple[float, Any] | None = None

    def views(self) -> list[View]:
        return self.owned.views()

    def _pick(self) -> Any:
        """这一次用哪个来源。结果留 OWNER_CACHE_S：取一张图先问能不能用、再取，中间不问第二遍。"""
        now = self.clock()
        if self._picked is None or not 0 <= now - self._picked[0] <= OWNER_CACHE_S:
            self._picked = (now, self.owned if self.owner() is not None else self.direct)
        return self._picked[1]

    def unavailable_reason(self) -> Optional[str]:
        self._picked = None   # 每次取图从这里开始，重新问
        return self._pick().unavailable_reason()

    def capture(self, view_id: str, timeout_s: float) -> Frame:
        source = self._pick()
        if source is self.owned:
            return source.capture(view_id, min(timeout_s, OWNED_TIMEOUT_S))
        return source.capture(view_id, timeout_s)   # direct 拿到锁以后自己再问一遍所有者

    def close(self) -> None:
        for source in (self.owned, self.direct):
            source.close()
