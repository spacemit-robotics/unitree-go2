"""通往 go2 的唯一出口（S-1）：连续命令（/cmd_vel_ai）过闸门（S-9），离散命令（切模式、技能）发出前查锁存和控制权。

别的模块不直接调 link 的 set_mode / send_velocity（tests/test_architecture.py 查）。测试模式下每条到达假驱动的命令
记进 `log`，测试口的 driver.since 读它（contracts/body/testing.md）。

直通（relay）：功能节点的输出比节拍快的（导航控制器 100 Hz，节拍 20 Hz），每一条在它自己的线程里马上过闸门发出去，
不等节拍、不抽样——中间隔一拍会让狗跟不上对方按时间排的轨迹。闸门一条不少：锁存、闸门为哪个动作
开着、epoch、命令的时刻、非有限值、限幅都照查。准不准直通由节拍定：动作每拍续一次许可（allow_relay），节拍自己发
任何一条（velocity、zero）都把许可撤掉；许可没了、过期了、闸门不放行时直通什么都不发，出零是节拍的事。
"""

from __future__ import annotations

import threading
from typing import Any

from ..go2.link import ModeReply
from ..go2.status import FLIP_MODES
from .ownership import GRACE_S

ZERO = (0.0, 0.0, 0.0)
RELAY_PERMIT_S = (
    0.25  # 直通许可的有效期：节拍每拍续（20 Hz）；这么久没续（节拍卡住了）就不再直通，go2 自己的命令超时接手
)
RELAY_LIVE_S = 0.1      # 最近这么久直通发过：节拍这一拍不再自己发（它手里那条更旧）
FLIP_IN_FLIGHT = "flip_in_flight"   # mode() 没发：go2 正在空翻


class Output:
    def __init__(self, link, latch, ownership, gate, clock) -> None:
        self.link, self.latch, self.ownership, self.gate, self.clock = link, latch, ownership, gate, clock
        self.last_velocity: tuple | None = None   # (at, vx, vy, yaw, reason)：最后一条发出去的速度
        self.answered_at = float("-inf")          # 最后一个 go2 可能照做的 set_mode 回来（接受或没回复）的时间
        self.log: list[dict[str, Any]] | None = None
        self._relay: tuple[str, float] | None = None     # 直通许可：(动作, 给的时刻)
        self._relayed: tuple[str, float] | None = None   # 最后一条直通发出去的：(动作, 时刻)
        # 闸门判定和发出放在一起：停止先锁存、再出零，之后不会有一条判定在锁存前、发出在零之后的速度
        self._send_lock = threading.Lock()
        self._follow_ticket = 0

    def _record(self, kind: str, name: str, values: dict[str, Any], moving: bool) -> None:
        if self.log is not None:
            self.log.append({"kind": kind, "name": name, "values": values, "moving": moving})

    # ---- 连续命令 ----

    def velocity(self, action_key: str, command: tuple, epoch: str, now: float, command_age_s: float = 0.0) -> str:
        """一个动作的一条速度：闸门没为这个动作开、锁存、epoch 变了、命令过期（command_age_s，功能节点的输出）、
        非有限值都出零，否则限幅。返回闸门的原因。"""
        with self._send_lock:
            self._relay = None
            velocity, reason = self.gate.forward(command, command_age_s, epoch, self.latch.latched, now)
            if self.gate.action_key != action_key:
                velocity, reason = ZERO, "gate_not_owned_by_action"
            reason = self._send(velocity, reason, now)
        return reason

    def zero(self, reason: str, now: float | None = None) -> None:
        with self._send_lock:
            self._relay = None
            if self._follow_ticket and self.follow_pending():
                self.link.send_follow(self._follow_ticket, False)
            else:
                self._follow_ticket = 0
            self._send(ZERO, reason, self.clock() if now is None else now)

    def follow_pending(self) -> bool:
        """A fresh, rotated ticket acknowledges withdrawal, even if start raced with cancel."""
        status = self.link.status()
        if status is not None and status.follow_agent:
            return True
        return bool(self._follow_ticket and (not self.ownership.fresh(status, self.clock())
                    or status.follow_ticket == self._follow_ticket))

    def follow(self, record, epoch, lease_until, now):
        """Renew only for this action. Every sample crosses the same gate as navigation."""
        with self._send_lock:
            status = self.link.status()
            ticket = record["ticket"]
            if (not self.ownership.drives(status) or not self.ownership.fresh(status, self.clock())
                    or not status.follow_ready or status.follow_busy or status.follow_ticket != ticket
                    or self.clock() >= lease_until or self.gate.action_key != record["action_key"]):
                return "follow_control_lost"
            sample = self.link.follow_sample(status.follow_start_ns if status.follow_agent else 0)
            msg, velocity, age = sample or (None, ZERO, 0.0)
            if age >= 0.25:  # Native controller also checks the original observation deadline.
                msg, velocity, age = None, ZERO, 0.0
            velocity, reason = self.gate.forward(velocity, age, epoch, self.latch.latched, now)
            if reason != "open":
                return reason
            self._relay = None
            self._follow_ticket = ticket
            self.link.send_follow(ticket, True, msg, velocity)
            if msg is not None:
                self.last_velocity = (now, *velocity, reason)
                self._record("continuous", "agent_follow", dict(zip(("vx", "vy", "wz"), velocity)),
                             velocity != ZERO)
            return ""

    def allow_relay(self, action_key: str, now: float) -> None:
        """这个动作的功能节点可以直通到下一拍（节拍里调，每拍续）。"""
        with self._send_lock:
            self._relay = (action_key, now)

    def relaying(self, action_key: str, now: float) -> bool:
        """这个动作最近有直通的速度发出去：节拍不用再发它手里那条。"""
        last = self._relayed
        # 两个线程各取的时刻：节拍的 now 是这一拍开头取的，这一拍里刚直通的那条会比它晚一点
        return last is not None and last[0] == action_key and abs(now - last[1]) <= RELAY_LIVE_S

    def relay(self, command: tuple, epoch: str, now: float, command_age_s: float = 0.0) -> str:
        """功能节点线程里来的一条速度（不在节拍线程）：有许可、闸门为拿许可的那个动作放行才发（照样限幅），
        否则什么都不发。返回原因。"""
        with self._send_lock:
            permit = self._relay
            if permit is None or abs(now - permit[1]) > RELAY_PERMIT_S:   # 许可的时刻是节拍线程取的，可能比 now 晚一点
                return "relay_not_permitted"
            velocity, reason = self.gate.forward(command, command_age_s, epoch, self.latch.latched, now)
            if reason == "open" and self.gate.action_key != permit[0]:
                reason = "gate_not_owned_by_action"
            if reason != "open":
                return reason
            reason = self._send(velocity, reason, now)
            if reason == "open":
                self._relayed = (permit[0], now)
        return reason

    def _send(self, velocity: tuple, reason: str, now: float) -> str:
        # ROS 状态可能比身体节拍先看到切档。包括逐条直通在内，非零输出都在这里重查。
        if velocity != ZERO:
            latest = self.link.status()
            if not self.ownership.drives(latest) or not self.ownership.fresh(latest, self.clock()):
                velocity, reason = ZERO, "ai_control_unconfirmed"
                self._relay = None
        self.link.send_velocity("ai_agent", *velocity)
        self.last_velocity = (now, *velocity, reason)
        self._record("continuous", "cmd_vel_ai", dict(zip(("vx", "vy", "wz"), velocity)),
                     any(v != 0.0 for v in velocity))
        return reason

    def moving(self) -> bool:
        """速度这个运动来源还在动：最后发出去的不是零（go2 节点自己的命令超时之前它会一直照着走）。"""
        last = self.last_velocity
        return last is not None and any(v != 0.0 for v in last[1:4])

    # ---- 离散命令 ----

    def mode(self, mode: str, *, safe: bool = False) -> ModeReply:
        """/go2/set_mode。safe 是安全停止、取消技能时回站立：锁存时也发。都要控制权在大脑——遥控在操作员手里时
        什么都不发，不和操作员抢（S-7）。

        发出去了等不到回复（unknown）：go2 可能已经照做，也可能过一阵才照做，按我们请求过记下（排在前面没回复的
        后面），迟到的切换不当成遥控接管。动作开头的请求照常接下，按实际状况结束（信封 E-8）；动作结束不算定案，
        要等后来的请求拿到回复（go2 按顺序处理 set_mode），或者 go2 照做了（动作已经结束的由 body 撤掉）。
        回站立没回复仍按没接受处理：大脑会升级停止，宁可多停一次。

        go2 正在空翻时不发，回 FLIP_IN_FLIGHT（没接受）。"""
        if not safe and self.latch.latched:
            return ModeReply(False, "stop_latched")
        before, now = self.link.status(), self.clock()
        blocker = self.ownership.mode_blocker(before, now)
        if blocker:
            return ModeReply(False, blocker)
        if before is not None and before.mode in FLIP_MODES and not before.protective_crouch:
            # 空翻做到一半不发任何模式，取消、安全停止的站立也不发：go2 收到别的模式立刻切过去，不等落地
            # （unitree-go2 controller.cpp set_mode：前跳、坐下、招手、直立 / 倒立都有收尾，空翻没有）。落地后它自己
            # FixStand、走 2 s、再 FixStand。状态是 5 Hz 采样：刚进空翻那 0.2 s 可能还看不到，那时狗还在地上摆
            # 预备姿势（后空翻、前空翻进模式后 0.6 s 以上才起跳），发了站立也只是不翻了。读运控源码得出，真机没验。
            self._record("discrete", "set_mode_withheld", {"mode": mode, "during": before.mode}, False)
            return ModeReply(False, FLIP_IN_FLIGHT)
        self._record("discrete", "set_mode", {"mode": mode}, not safe)
        reply = self.link.set_mode(mode)
        if reply.accepted or reply.unknown:
            self.answered_at = self.clock()
            self.ownership.requested(mode, before, now, reply.message, unconfirmed=not reply.accepted)
        return reply

    def shows_requests(self, status) -> bool:
        """`status` 是最后一个 set_mode 回来一个状态周期以后收到的：看得出 go2 怎么处理了它（节点按顺序处理，
        也包括更早的）。之前的快照可能还是请求前的样子，比如技能前的 FixStand 还没开始。"""
        return status.received_at - self.answered_at > GRACE_S
