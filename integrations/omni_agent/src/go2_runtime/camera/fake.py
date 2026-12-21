"""假相机：测试和 --test-mode 用，生产模式开不了（app.check）。

每次交一张 1×1 的灰色 JPEG（旧边车 fake_camera.py 的那张），JFIF 头后面插一段注释写上序号，所以每张字节都不同，
过得了 RepeatGuard；时刻是本机单调时钟。不引入图像库。

能注入的情况：没就绪（`not_ready`）、交来的是上一张（`repeat`）、守着时限等满再报超时（`timeout`，快照节点等不到
新帧的样子）、卡住不返回（`hang`，直到 `inject("hang", False)` 或 close：最糟的后端）、慢（`delay_s`）。
"""

from __future__ import annotations

import base64
import threading
import time
from typing import Callable, Optional

from .backend import CameraUnavailable, Frame, View

TINY_JPEG = base64.b64decode(
    "/9j/4AAQSkZJRgABAQEASABIAAD/2wBDAP//////////////////////////////////////////////////////////////"
    "////////////////////////////////////////wAALCAABAAEBAREA/8QAFAABAAAAAAAAAAAAAAAAAAAACf/EABQQAQAAAAAAAAAAAAAAAAAAAAD/"
    "2gAIAQEAAD8AKp//2Q==")
FAULTS = ("not_ready", "repeat", "timeout", "hang")
VIEWS = (View("front", "前方"),)


def numbered_jpeg(n: int) -> bytes:
    """TINY_JPEG 在 JFIF 头（APP0）后面插一段注释（COM）"fake <n>"：还是合法的 JPEG，字节随 n 变。"""
    at = 4 + int.from_bytes(TINY_JPEG[4:6], "big")
    comment = f"fake {n:06d}".encode()
    return TINY_JPEG[:at] + b"\xff\xfe" + (len(comment) + 2).to_bytes(2, "big") + comment + TINY_JPEG[at:]


class FakeCamera:
    name = "fake"

    def __init__(self, clock_ns: Callable[[], int] = time.monotonic_ns) -> None:
        self.clock_ns = clock_ns
        self._lock = threading.Lock()
        self.faults: set[str] = set()
        self.reason = "假相机没就绪"
        self.delay_s = 0.0
        self.captures = 0          # 交出去的帧数
        self.calls = 0             # capture 被调的次数
        self._last: Optional[bytes] = None
        self._released = threading.Event()
        self._released.set()

    # ---- 测试用 ----

    def inject(self, fault: str, on: bool = True) -> None:
        if fault not in FAULTS:
            raise ValueError(f"不认识的故障 {fault}")
        with self._lock:
            (self.faults.add if on else self.faults.discard)(fault)
        if fault == "hang":
            (self._released.clear if on else self._released.set)()

    def close(self) -> None:
        self._released.set()

    # ---- Camera ----

    def views(self) -> list[View]:
        return list(VIEWS)

    def unavailable_reason(self) -> Optional[str]:
        with self._lock:
            return self.reason if "not_ready" in self.faults else None

    def capture(self, view_id: str, timeout_s: float) -> Frame:
        with self._lock:
            self.calls += 1
            faults, delay = set(self.faults), self.delay_s
        if "hang" in faults:
            self._released.wait()
        if "timeout" in faults:
            time.sleep(timeout_s)
            raise CameraUnavailable(f"假相机 {timeout_s:.2f} s 内等不到新帧")
        if delay:
            time.sleep(delay)
        with self._lock:
            if "repeat" in faults and self._last is not None:
                data = self._last
            else:
                self.captures += 1
                data = self._last = numbered_jpeg(self.captures)
        return Frame(data, self.clock_ns(), "monotonic")
