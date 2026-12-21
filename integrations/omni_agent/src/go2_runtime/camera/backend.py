"""相机后端的接口：runtime 和相机来源之间的窄接口。

示例使用导航栈已有的快照服务（snapshot.py），每次请求一帧 JPEG，不直接打开相机。
其他相机来源可以实现 `Camera` 接口，在
config.py 的 `CAMERA_BACKENDS` 加上名字、app.py 的 build_camera() 里构造它。一次只取一张、时限、重复帧、帧文件、
错误码都在 worker.py 和 server.py，不用动。

取图和运动安全无关：后端不能拿 go2 的 link、不碰 safety、不建发布者（tests/test_architecture.py 查）；runtime
也不拿 body 的锁调它，后端卡住拖不住停止。

线程和时延：
- runtime 只在一个线程里调这些方法（worker.py），一个接一个，不会并发。
- `views()` 只在构造 worker 时调一次，要很快返回；视角表起来以后不变。
- `capture()` 可以阻塞，但要在 `timeout_s` 内返回；超时抛 `CameraUnavailable`。卡过总时限，runtime 先回
  `not_ready`，之后的请求也回 `not_ready`，直到它返回。
- 时间戳照实给：`stamp_ns` 是这一帧的时刻，`clock_domain` 是它的时钟域（contracts/envelope E-3：本机单调时钟是
  `monotonic`，和 runtime 的 `time.monotonic_ns()` 同一个钟）。说是 `monotonic` 的，runtime 会核对它落在这次
  请求前后的合理窗口里（worker.py）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol


@dataclass(frozen=True)
class View:
    view_id: str     # 进 camera.views 和帧文件名：只用字母、数字、下划线
    label: str       # 给人看的名字（中文）


@dataclass(frozen=True)
class Frame:
    """一帧编码好的图。"""

    jpeg: bytes
    stamp_ns: int        # 这一帧的时刻
    clock_domain: str    # stamp_ns 的时钟域，例如 "monotonic"


class CameraUnavailable(Exception):
    """这次取不到图：相机或来源没就绪、超时、来源报错、回的东西不对。reason 给人看（中文），进 not_ready 的 message。"""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


class CameraError(Exception):
    """取图的拒绝回复：code 是 body/1 的码（unsupported、busy、not_ready、bad_request、internal），message 给人看。"""

    def __init__(self, code: str, message: str = "") -> None:
        super().__init__(message or code)
        self.code, self.message = code, message


class Camera(Protocol):
    """一个相机来源的适配器。语义和约定见模块说明。"""

    name: str   # 后端名，进诊断（status 的 x.camera）

    def views(self) -> list[View]:
        """能取的视角。"""

    def unavailable_reason(self) -> Optional[str]:
        """现在取不了图的原因（中文，例如"快照服务不在"）；能取是 None。每次取图前问一次。"""

    def capture(self, view_id: str, timeout_s: float) -> Frame:
        """取 view_id 的下一帧，timeout_s 内返回；取不到抛 CameraUnavailable。"""

    def close(self) -> None:
        """退出时调。"""
