"""快照节点后端：std_srvs/Trigger 客户端，调用现场已运行的左目快照节点。

快照节点订阅导航栈发的左目 MPP 帧描述（/camera/left/frame_desc），收到请求后等下一张新帧（最多 650 ms），导入
MPP 缓冲区、NV12 转 RGB、编 JPEG（质量 85），base64 后放进 Trigger 回复的 message（JSON）里。runtime 不打开相机、
不链接 MPP。回复的解析在 `parse_reply()`，不要 rclpy，单测直接喂它。

DDS：快照节点要访问 MPP 设备，旧部署用 root 跑；适配器使用独立用户。Fast DDS 同机走共享内存时跨用户
收不到数据，所以这个进程只走 UDP（go2/ros.py 的 use_udp_transport）。快照节点要和相机在同一个 domain；
`camera.ros_domain_id` 和 runtime 的 domain 不同时，另开一个 rclpy 上下文加入那个 domain。
"""

from __future__ import annotations

import base64
import binascii
import json
import os
import threading
from typing import Any, Optional

from .backend import CameraUnavailable, Frame, View

NODE_NAME = "go2_runtime_camera"
VIEWS = (View("front", "前方"),)          # 快照节点取的是左目，装在机身正前方
CLOCKS = {"host_monotonic_receive": "monotonic"}   # 快照节点的 clock_id → body/1 的 clock_domain
NODE_ERRORS = {   # 快照节点 left_snapshot.cpp 回的 error → 给人看的原因
    "camera_frame_timeout": "快照节点 650 ms 内等不到相机的新帧：导航栈的相机在出帧吗（/camera/left/frame_desc，"
                            "和快照节点同一个 domain）？",
    "import_failed": "快照节点导入 MPP 缓冲区失败：相机生产者重启过的话，快照节点要跟着重启",
    "buffer_map_failed": "快照节点映射 MPP 缓冲区失败",
    "read_sync_failed": "快照节点同步 dma-buf 失败",
    "invalid_nv12_layout": "相机帧不是快照节点认得的 NV12 布局（看导航栈的 camera.json）",
    "jpeg_failed": "快照节点编 JPEG 失败",
    "jpeg_too_large": "快照节点编出来的 JPEG 超过 1 MiB",
}


def parse_reply(success: bool, message: str, view_id: str) -> Frame:
    """快照节点的 Trigger 回复 → 一帧；取不到、回的东西不对抛 CameraUnavailable。

    成功时 message 是 {"frames": [{"view_id", "mime_type", "data_base64", "captured_at": {"time_ns", "clock_id"}}],
    …}；captured_at 是快照节点在本机单调时钟上收到这张新帧的时刻（clock_id host_monotonic_receive，曝光到收到的
    延迟没标定）。失败时 success 为假，message 是 {"error": "<原因>"}。"""
    try:
        result = json.loads(message)
    except (TypeError, ValueError):
        raise CameraUnavailable(f"快照节点回的不是 JSON：{str(message)[:80]!r}") from None
    if not isinstance(result, dict):
        raise CameraUnavailable("快照节点回的不是 JSON 对象")
    if not success:
        code = str(result.get("error") or "unknown")
        raise CameraUnavailable(f"{NODE_ERRORS.get(code, '快照节点报错')}（{code}）")
    frames = result.get("frames")
    if not isinstance(frames, list):
        raise CameraUnavailable("快照节点的回复里没有 frames")
    match = [f for f in frames if isinstance(f, dict) and f.get("view_id") == view_id]
    if not match:
        raise CameraUnavailable(f"快照节点的回复里没有视角 {view_id} 的帧")
    f = match[0]
    if f.get("mime_type", "image/jpeg") != "image/jpeg":
        raise CameraUnavailable(f"快照节点回的不是 JPEG：{f.get('mime_type')!r}")
    data = f.get("data_base64")
    if not isinstance(data, str) or not data:
        raise CameraUnavailable("快照节点的帧里没有 data_base64")
    try:
        jpeg = base64.b64decode(data, validate=True)
    except (binascii.Error, ValueError):
        raise CameraUnavailable("快照节点的 data_base64 解不开") from None
    stamp = f.get("captured_at")
    if not isinstance(stamp, dict) or type(stamp.get("time_ns")) is not int:
        raise CameraUnavailable("快照节点的帧里没有 captured_at.time_ns")
    domain = CLOCKS.get(stamp.get("clock_id"))
    if domain is None:
        raise CameraUnavailable(f"快照节点的时钟 {stamp.get('clock_id')!r} 不认识，时刻没法照实填")
    return Frame(jpeg, stamp["time_ns"], domain)


def _joined_domain(context) -> int:
    try:
        return int(context.get_domain_id())
    except Exception:  # noqa: BLE001 — 和 go2/ros.py 的 domain_id 一样退回环境变量
        value = os.environ.get("ROS_DOMAIN_ID", "").strip()
        return int(value) if value.isdigit() else 0


class SnapshotCamera:
    name = "snapshot"

    def __init__(self, service: str, *, domain_id: Optional[int] = None, node_name: str = NODE_NAME) -> None:
        """service：快照节点的 Trigger 服务名；domain_id：快照节点所在的 DDS domain，None 是 runtime 的 domain。
        要先 go2.ros.init()（app.build 做了）。"""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.utilities import get_default_context
        from std_srvs.srv import Trigger

        from ..go2.ros import spin_quietly, use_udp_transport

        self.service = service
        self._rclpy, self._Trigger = rclpy, Trigger
        self.context: Any = None                 # None：进程默认的上下文（和 go2 节点同一个 domain）
        self._owns_context = False
        joined = _joined_domain(get_default_context())
        if domain_id is not None and domain_id != joined:
            use_udp_transport()                  # 环境变量全进程一份，ros.init 已经设过；再设一次不改已有的
            self.context, self._owns_context = rclpy.Context(), True
            rclpy.init(context=self.context, domain_id=domain_id, signal_handler_options=SignalHandlerOptions.NO)
        self.domain_id = joined if domain_id is None else domain_id
        self.node = rclpy.create_node(node_name, context=self.context)
        self.client = self.node.create_client(Trigger, service)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._spinner = threading.Thread(target=spin_quietly, args=(self.executor,), name="rclpy-camera",
                                         daemon=True)
        self._spinner.start()

    def views(self) -> list[View]:
        return list(VIEWS)

    def unavailable_reason(self) -> Optional[str]:
        if self.client.service_is_ready():
            return None
        return (f"快照服务 {self.service} 不在（DDS domain {self.domain_id}）：快照节点要在导航栈之后起、"
                "和相机同一个 domain")

    def capture(self, view_id: str, timeout_s: float) -> Frame:
        future = self.client.call_async(self._Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            remove = getattr(self.client, "remove_pending_request", None)   # 晚到的回复不再挂在客户端上
            remove(future) if remove is not None else future.cancel()
            raise CameraUnavailable(f"快照节点 {timeout_s:.2f} s 内没回复")
        try:
            response = future.result()
        except Exception as e:  # noqa: BLE001
            raise CameraUnavailable(f"调快照服务出错：{e}") from None
        if response is None:
            raise CameraUnavailable("调快照服务没拿到回复")
        return parse_reply(bool(response.success), str(response.message), view_id)

    def close(self) -> None:
        try:
            self.executor.shutdown()
            self._spinner.join(2)
            self.node.destroy_node()
            if self._owns_context and self.context.ok():
                self._rclpy.shutdown(context=self.context)
        except Exception:  # noqa: BLE001 — 退出时别拦住后面的关闭
            pass
