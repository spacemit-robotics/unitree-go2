"""测试模式：假 go2 当假驱动，加上测试口 bodytest/1（contracts/body/testing.md）。

只由命令行 --test-mode 打开；本机配置开不了，生产模式没有测试口。sources.list、source.hang 在 server.py。
配了假导航（navigation.backend = "fake"）时，node.publish 由假导航扮演一直发速度的规划器（SC-11）。
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable

from .body import Body, Reply
from .go2.fake import FakeGo2, RealTimeTicker
from .go2.link import ModeReply
from .navigation.fake import FakeNavigator
from .safety.readiness import FakeTelemetry


def fake_body(config) -> tuple["TestLink", FakeTelemetry, Callable[[], None]]:
    """假 go2（按真时间走）和跟着它动的假身体；返回 (link, telemetry, 停下假 go2 的函数)。"""
    fake = FakeGo2(now=time.monotonic(), ros_domain_id=config.ros_domain_id or 0,
                   robot=config.go2_robot or "go2-demo", ai_gait="supermimic_rough")
    fake.set_mode("ai_agent")          # 操作员把狗交给大脑（遥控切到 AI 档）
    ticker = RealTimeTicker(fake).start()
    telemetry = FakeTelemetry(localized=False).follow(fake)
    telemetry.strides = True           # 和真狗一样：没有定位，前后走的距离靠步幅
    return TestLink(fake), telemetry, ticker.stop


class TestLink:
    """假 go2 外面包一层：driver.fail_safe_stop 时拒绝站立（本体安全停止）。"""

    def __init__(self, fake) -> None:
        self.fake = fake
        self.ros_domain_id = fake.ros_domain_id
        self.refuse_stand = False

    def status(self):
        return self.fake.status()

    def set_mode(self, mode: str) -> ModeReply:
        if self.refuse_stand and mode == "stand":
            return ModeReply(False, "测试口：假驱动拒绝站立")
        return self.fake.set_mode(mode)

    def send_velocity(self, source: str, vx: float, vy: float, yaw: float) -> None:
        self.fake.send_velocity(source, vx, vy, yaw)


def fake_navigator(config, telemetry: FakeTelemetry) -> FakeNavigator:
    """假导航：地名在配置里，位姿读假身体的真实位姿（它只跟着假 go2 收到的速度动）。"""
    return FakeNavigator([(p.name, p.x, p.y) for p in config.navigation.places], lambda: dict(telemetry.pose))


class TestPort:
    SUPPORTS = ("driver.mark", "driver.since", "control.set", "capability.set", "effects.set",
                "driver.fail_safe_stop", "storage.stall", "sources.list", "source.hang")

    def __init__(self, body: Body, link: TestLink, telemetry) -> None:
        self.body, self.link, self.telemetry = body, link, telemetry
        # 假功能节点：有假导航才有（它的输出走导航动作平时的路径）
        self.supports = self.SUPPORTS + (("node.publish",) if isinstance(body.navigator, FakeNavigator) else ())
        body.output.log = []
        body.on_action = self._on_action

    def _on_action(self, capability_id: str | None, args: dict[str, Any] | None) -> None:
        """effects.set deviate：这个动作走（转）到目标的 scale 倍就卡住，runtime 自己的闭环看得出来。"""
        self.telemetry.travel_budget_m = self.telemetry.turn_budget_rad = None
        mode, scale = self.body.effects_mode
        if mode != "deviate" or capability_id is None:
            return
        if capability_id == "move_relative":
            self.telemetry.travel_budget_m = scale * float(args["distance_m"])
        elif capability_id == "rotate_relative":
            self.telemetry.turn_budget_rad = scale * math.radians(float(args["angle_deg"]))
        elif capability_id == "navigate_place" and isinstance(self.body.navigator, FakeNavigator):
            x, y = self.body.navigator.where(args["place"])
            self.telemetry.travel_budget_m = scale * math.hypot(x - self.telemetry.pose["x"],
                                                                y - self.telemetry.pose["y"])

    def handle(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        body = self.body
        if name == "driver.mark":
            return {"mark": len(body.output.log)}
        if name == "driver.since":
            mark = args.get("mark", 0)
            if type(mark) is not int or mark < 0:
                raise Reply("bad_request", "mark 要是 driver.mark 回的数")
            return {"commands": body.output.log[mark:]}
        if name == "control.set":
            # 操作员拿遥控：放下（passive）就是抢回控制；重新选 AI 档就是交还给大脑。直接对假 go2 发，不经 runtime
            self.link.fake.set_mode("ai_agent" if args.get("owned") else "passive")
            return {}
        if name == "capability.set":
            cid = args.get("capability_id")
            if cid not in body.runners:
                raise Reply("bad_request", f"没有能力 {cid}")
            with body.lock:
                if args.get("available"):
                    body.unavailable.pop(cid, None)
                else:
                    body.unavailable[cid] = str(args.get("reason") or "test")
                body.capabilities_changed()
            return {}
        if name == "effects.set":
            mode = args.get("mode", "normal")
            if mode not in ("normal", "open_loop", "deviate"):
                raise Reply("bad_request", "mode 要是 normal / open_loop / deviate")
            body.effects_mode = (mode, float(args.get("scale", 1.0)))
            return {}
        if name == "driver.fail_safe_stop":
            self.link.refuse_stand = bool(args.get("fail"))
            return {}
        if name == "storage.stall":
            (body.latch.stall.set if args.get("stall") else body.latch.stall.clear)()
            return {}
        if name == "node.publish" and name in self.supports:
            rate, duration = args.get("rate_hz", 100), args.get("duration_s", 1.0)
            if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and 0 < v <= 1000
                       for v in (rate, duration)):
                raise Reply("bad_request", "rate_hz、duration_s 要是正数")
            body.navigator.publish(rate, duration)
            return {}
        raise Reply("unsupported", f"不认识的指令 {name}")
