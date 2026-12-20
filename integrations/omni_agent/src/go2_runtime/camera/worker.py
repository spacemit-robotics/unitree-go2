"""runtime 这边的取图：把相机后端关在一个线程里（不是适配器，接新相机不用改它）。

- 一次只取一张：上一张还在取（没过时限）回 `busy`；上一张卡在后端里过了时限还没返回回 `not_ready`，直到它返回。
- 信封层只调 `begin()`（拿一下这里自己的小锁就返回，不调后端），等它给的 Future；对后端的调用、查帧、写帧文件
  全在这个线程里。不拿 body 的锁：取图和运动安全无关，卡住拖不住停止、节拍和别的指令。
- 总时限 timeout_s 由信封层掐（server.py）；后端只拿到 timeout_s 减去留给写文件的余量，过了时限才回来的帧丢掉。
- 后端交来的帧在这里查：类型、JPEG 头尾、大小；时钟域是 monotonic 的，时刻要落在这次请求前后的窗口里（不然要么
  是旧帧，要么不是本机单调时钟，照实填不了）；和最近 REPEAT_WINDOW 张一模一样的拒绝（RepeatGuard）。
"""

from __future__ import annotations

import collections
import hashlib
import logging
import queue
import re
import threading
import time
from concurrent.futures import Future, InvalidStateError
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from .backend import CameraError, CameraUnavailable, Frame
from .frames import FrameStore

log = logging.getLogger(__name__)

WRITE_MARGIN_S = 0.2              # 总时限里留给查帧、写文件、回复的余量；后端只拿到剩下的
REPEAT_WINDOW = 64                # RepeatGuard 记住的最近几张（旧边车 vision.py 的值）
EARLIEST_BEFORE_NS = 1_000_000_000   # monotonic 帧最多比请求早这么多（快照节点取的是请求之后的新帧）
MAX_JPEG_BYTES = 8 << 20          # 快照节点自己限 1 MiB
VIEW_ID = re.compile(r"^[A-Za-z0-9_]{1,32}$")


class RepeatGuard:
    """和最近 window 张里的某张字节完全一样就拒绝：传感器噪声让真帧逐字节不同，一样的是旧缓冲区。
    相机重启后可能循环返回旧图，即使帧号和时间戳都在更新。
    被拒的不记，循环的旧帧一直被拒。"""

    def __init__(self, window: int = REPEAT_WINDOW) -> None:
        self.seen: collections.deque[bytes] = collections.deque(maxlen=window)

    def check(self, data: bytes) -> bool:
        """新帧记下、回真；重复的回假。"""
        digest = hashlib.sha1(data).digest()
        if digest in self.seen:
            return False
        self.seen.append(digest)
        return True


@dataclass
class Job:
    view_ids: tuple[str, ...]
    started: float                   # time.monotonic()
    started_ns: int                  # time.monotonic_ns()，查帧的时刻用
    deadline: float                  # 总时限到的时刻
    future: Future = field(default_factory=Future)


def frame_problem(frame: Any) -> str:
    """后端交来的帧哪里不对；对的是空串。"""
    if not isinstance(frame, Frame):
        return f"不是 Frame：{type(frame).__name__}"
    if not isinstance(frame.jpeg, (bytes, bytearray)) or len(frame.jpeg) < 4:
        return "没有图"
    if len(frame.jpeg) > MAX_JPEG_BYTES:
        return f"图太大（{len(frame.jpeg)} 字节）"
    if frame.jpeg[:2] != b"\xff\xd8" or frame.jpeg[-2:] != b"\xff\xd9":
        return "不是完整的 JPEG（头尾不对）"
    if type(frame.stamp_ns) is not int or frame.stamp_ns < 0:
        return f"stamp_ns 要是非负整数：{frame.stamp_ns!r}"
    if not isinstance(frame.clock_domain, str) or not frame.clock_domain:
        return f"clock_domain 要是非空字符串：{frame.clock_domain!r}"
    return ""


class CameraWorker:
    def __init__(self, backend, store: FrameStore, timeout_s: float, *,
                 clock: Callable[[], float] = time.monotonic, clock_ns: Callable[[], int] = time.monotonic_ns) -> None:
        self.backend, self.store, self.timeout_s = backend, store, float(timeout_s)
        self.clock, self.clock_ns = clock, clock_ns
        self.name = str(getattr(backend, "name", "?"))
        self._views = self._check_views(backend.views())
        self.repeats = RepeatGuard()
        self._lock = threading.Lock()        # 只护 _job 和诊断；拿着它从不调后端
        self._job: Optional[Job] = None
        self._jobs: queue.SimpleQueue[Optional[Job]] = queue.SimpleQueue()
        self._captured = 0
        self._problem: Optional[str] = None
        self._thread = threading.Thread(target=self._run, name="camera-backend", daemon=True)
        self._thread.start()

    @staticmethod
    def _check_views(views) -> tuple[dict[str, str], ...]:
        out = []
        for v in views:
            if not VIEW_ID.match(getattr(v, "view_id", "") or "") or not isinstance(getattr(v, "label", None), str):
                raise ValueError(f"相机后端的视角不对：{v!r}")
            out.append({"view_id": v.view_id, "label": v.label})
        if len({v["view_id"] for v in out}) != len(out):
            raise ValueError("相机后端的视角有重复")
        return tuple(out)

    # ---- 信封层用的（不阻塞）----

    def views(self) -> list[dict[str, str]]:
        return [dict(v) for v in self._views]

    def begin(self, view_ids: Any) -> Future:
        """受理一次取图，回 Future：结果是 camera.capture 的回复 data，失败是 CameraError。
        参数不对、上一张没取完时直接抛 CameraError。"""
        if (not isinstance(view_ids, list) or not view_ids or not all(isinstance(v, str) and v for v in view_ids)
                or len(set(view_ids)) != len(view_ids)):
            raise CameraError("bad_request", "view_ids 要是不重复的视角 id 列表，至少一个")
        known = {v["view_id"] for v in self._views}
        unknown = [v for v in view_ids if v not in known]
        if unknown:
            raise CameraError("unsupported", f"没有视角 {'、'.join(unknown)}（有：{'、'.join(sorted(known))}）")
        now = self.clock()
        with self._lock:
            job = self._job
            if job is not None:
                if now >= job.deadline:
                    raise CameraError("not_ready", f"上一次取图卡在相机后端（{self.name}）里 "
                                                   f"{now - job.started:.1f} s 没返回")
                raise CameraError("busy", "正在取上一张")
            job = self._job = Job(tuple(view_ids), now, self.clock_ns(), now + self.timeout_s)
        self._jobs.put(job)
        return job.future

    def state(self) -> dict[str, Any]:
        """诊断（status 的 x.camera），不调后端。"""
        with self._lock:
            return {"backend": self.name, "capturing": self._job is not None, "captured": self._captured,
                    "last_problem": self._problem}

    def close(self) -> None:
        self._jobs.put(None)

    # ---- 线程 ----

    def _run(self) -> None:
        try:
            self.store.prepare()
        except OSError as e:   # 取图时再试；先记下，别让线程停
            log.warning("帧目录 %s 用不了：%s", self.store.dir, e)
            self._note(f"帧目录 {self.store.dir} 用不了：{e}")
        while True:
            job = self._jobs.get()
            if job is None:
                return
            try:
                result: Any = self._capture(job)
            except CameraError as e:
                result = e
            except Exception as e:  # noqa: BLE001 — 这个线程不能停
                log.exception("取图出错")
                result = CameraError("internal", f"取图出错：{e}")
            with self._lock:
                self._job = None
                if isinstance(result, CameraError):
                    self._problem = result.message
                else:
                    self._captured += 1
            if isinstance(result, CameraError):
                log.warning("取图没成：%s %s", result.code, result.message)
            try:
                (job.future.set_exception if isinstance(result, CameraError) else job.future.set_result)(result)
            except InvalidStateError:   # 等它的人取消了
                pass

    def _capture(self, job: Job) -> dict[str, Any]:
        reason = self._ask("问相机能不能用", self.backend.unavailable_reason)
        if reason is not None:
            raise CameraError("not_ready", str(reason) or f"相机后端（{self.name}）没就绪")
        frames = []
        for view_id in job.view_ids:
            left = job.deadline - WRITE_MARGIN_S - self.clock()
            if left <= 0:
                raise CameraError("not_ready", f"取图超时（{self.timeout_s:g} s）")
            frame = self._ask("取图", lambda: self.backend.capture(view_id, left))
            after_ns = self.clock_ns()
            if self.clock() > job.deadline:
                raise CameraError("not_ready", f"相机后端过了时限（{self.timeout_s:g} s）才返回，这一帧不要了")
            problem = frame_problem(frame)
            if problem:
                raise CameraError("not_ready", f"相机后端（{self.name}）交来的帧不对：{problem}")
            if frame.clock_domain == "monotonic" and not (
                    job.started_ns - EARLIEST_BEFORE_NS <= frame.stamp_ns <= after_ns):
                raise CameraError("not_ready", f"帧的时刻不在这次请求前后（比请求早 "
                                               f"{(job.started_ns - frame.stamp_ns) / 1e9:.3f} s）：是旧帧，"
                                               "或者不是本机的单调时钟")
            if not self.repeats.check(bytes(frame.jpeg)):
                raise CameraError("not_ready", "相机在重复以前的帧（相机或导航栈可能重启过，快照节点要跟着重启）")
            try:
                path = self.store.write(view_id, bytes(frame.jpeg))
            except OSError as e:
                raise CameraError("internal", f"帧文件写不出去（{self.store.dir}）：{e}") from None
            frames.append({"view_id": view_id, "image": {"kind": "file", "path": path},
                           "stamp_ns": frame.stamp_ns, "clock_domain": frame.clock_domain})
        return {"frames": frames}

    def _ask(self, what: str, fn):
        """调后端：取不到图的（CameraUnavailable）回 not_ready 带原因；后端自己出错也是 not_ready。"""
        try:
            return fn()
        except CameraUnavailable as e:
            raise CameraError("not_ready", e.reason) from None
        except Exception as e:  # noqa: BLE001
            log.exception("相机后端%s出错", what)
            raise CameraError("not_ready", f"相机后端（{self.name}）{what}出错：{e}") from None

    def _note(self, problem: str) -> None:
        with self._lock:
            self._problem = problem
