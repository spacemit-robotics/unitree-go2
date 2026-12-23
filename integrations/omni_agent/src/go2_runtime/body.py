"""body/1 的核心：状态快照、租约和 epoch、动作表、效果核验、接管，以及停止要用的几步（contracts/body、
contracts/safety）。

同步代码：节拍线程（`tick`）和信封层的工作线程都调它；go2 的 set_mode 是阻塞调用，所以不在信封的事件循环里调。
动作路径由 `lock` 护着，租约另有 `lease_lock`（续租不排在提交后面）；加锁顺序先 lock 后 lease_lock。
停止里要立即生效的几步（锁存、作废 epoch、关闸、出零）两把锁都不拿（S-4），由 server.py 按 S-3 的顺序调。
"""

from __future__ import annotations

import itertools
import logging
import math
import re
import secrets
import threading
import time
from typing import Any, Callable

from .actions.follow import FollowRunner
from .actions.motion import LIMITS, MOVE_LIMITS, motion_runners
from .actions.navigate import NavigateRunner, RelocalizeRunner
from .actions.skills import HIGH, KEEPS_MOVING, POSTURES, SkillRunner, posture_of, skill_runners
from .errors import NotInterruptible, RuntimeRejected
from .go2.status import FINITE_MODES, LONG_FINITE_MODES
from .navigation.worker import BackendWorker
from .safety import readiness
from .safety.gate import VelocityGate
from .safety.latch import Latch, wall
from .safety.output import FLIP_IN_FLIGHT, Output
from .safety.ownership import NOT_OWNED, Ownership

log = logging.getLogger(__name__)

CONTRACT = "body/1"
KEY = re.compile(r"^[A-Za-z0-9:_.\-]{1,256}$")
TERMINAL = ("succeeded", "failed", "canceled")
KEEP_ENDED = 200                     # actions.list 保留的已结束记录（这次启动）
STATE_PERIOD_S = 0.2                 # state.changed 限频；锁存、控制权变化不等
HEADING_TOLERANCE_DEG = round(math.degrees(LIMITS["heading_error_rad"]), 1)
DISTANCE_TOLERANCE_M = MOVE_LIMITS["distance_error_m"]
CLOSED_LOOP_DISTANCE = ("leg_stride", "localization")
# runner 拒绝的原因 → body/1 的拒绝码；其余都算身体现在不能动（blocked，原因放进 blockers）
REJECTIONS = {"invalid_parameters": "invalid_args", "invalid_rotation_direction": "invalid_args",
              "invalid_rotation_angle": "invalid_args", "invalid_move_direction": "invalid_args",
              "invalid_move_distance": "invalid_args", "unknown_place": "invalid_args",
              "navigation_unavailable": "unavailable", "stop_latched": "stop_latched"}
SOURCES = ("velocity", "skill")      # 登记的运动来源（S-2）；接了导航再加 navigation
NOT_ARMED = "要操作员先布防才能做（在机器人上执行 ./run.sh ctl arm，限时）"   # 大脑会照着说给用户听
RELAY_AHEAD_S = 0.2                  # 直通来的速度时刻比现在晚一点（两个线程各取的单调时钟）照常用；再晚是时钟不对


class Reply(Exception):
    """一条拒绝回复。"""

    def __init__(self, code: str, message: str = "", **data: Any) -> None:
        super().__init__(code)
        self.code, self.message, self.data = code, message, data


def check_args(schema: dict[str, Any], args: Any) -> tuple[dict[str, Any], str]:
    """按描述符的 input_schema 查参数、补默认值；返回 (补好的参数, 不对的原因)。只认这里用到的子集。"""
    if not isinstance(args, dict):
        return {}, "args 要是对象"
    props = schema.get("properties", {})
    for name in schema.get("required", []):
        if name not in args:
            return {}, f"缺少 {name}"
    out = {}
    for name, value in args.items():
        prop = props.get(name)
        if prop is None:
            return {}, f"不认识的参数 {name}"
        if "enum" in prop and value not in prop["enum"]:
            return {}, f"{name} 要是 {prop['enum']} 之一"
        if prop.get("type") == "number":
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                return {}, f"{name} 要是数"
            if not prop.get("minimum", value) <= value <= prop.get("maximum", value):
                return {}, f"{name} 要在 {prop.get('minimum')}～{prop.get('maximum')}"
        out[name] = value
    for name, prop in props.items():
        if name not in out and "default" in prop:
            out[name] = prop["default"]
    return out, ""


class Body:
    """`emit(name, data)` 把事件交给信封层，`request_stop(reason, code)` 请它按 S-3 停止；两个都要线程安全。
    `navigator`：导航后端（navigation/backend.py），None 是不提供 navigate_place。对后端的调用全在
    `navigation`（navigation/worker.py）自己的线程里，这里只投递请求、读快照；`navigation_threaded=False`
    时由调用方一轮轮调 navigation.cycle()（测试按模拟时钟推）。
    `camera`：取图（camera/worker.py 的 CameraWorker），None 是没有相机。只由信封层调，这里只读它的诊断。"""

    def __init__(self, config, link, telemetry, *, navigator=None, navigation_threaded: bool = True, camera=None,
                 clock: Callable[[], float] = time.monotonic,
                 emit: Callable[[str, dict], None] = lambda *_: None,
                 request_stop: Callable[[str, str], None] = lambda *_: None) -> None:
        self.config, self.link, self.telemetry, self.clock = config, link, telemetry, clock
        self.emit, self.request_stop = emit, request_stop
        self.lock = threading.RLock()
        self.lease_lock = threading.RLock()
        self.boot = secrets.token_hex(4)
        self._n = itertools.count(1)
        self.epoch = f"{self.boot}.0"
        self._stopped_epoch: tuple[str, str] | None = None
        self.latch = Latch(config.latch_file)
        self.ownership = Ownership(config.go2_status_max_age_s, expected_domain=config.ros_domain_id,
                                   expected_robot=config.go2_robot, local_domain=getattr(link, "ros_domain_id", None))
        self.gate = VelocityGate(config.limits)
        self.output = Output(link, self.latch, self.ownership, self.gate, clock)
        self.navigator = navigator                     # 后端本身：只给测试口和诊断用，不直接调
        self.camera = camera
        self.navigation = None if navigator is None else BackendWorker(navigator, clock, threaded=navigation_threaded)
        if self.navigation is not None:
            self.navigation.clear()   # 后端清理自己的目标。PCT 不覆盖其他程序的路线
            self.navigation.relay_to(self._relay_velocity)   # 控制器比节拍快的后端：每条过闸门直通（output.relay）
        navigation = [NavigateRunner(self.navigation, config.navigation), RelocalizeRunner(self.navigation)] \
            if navigator is not None else []
        self.runners: dict[str, Any] = {r.capability_id: r for r in
                                        skill_runners(off=config.skills_off) + motion_runners() + navigation}
        if hasattr(link, "send_follow"):
            self.runners[FollowRunner.capability_id] = FollowRunner(link, config.follow)
        self.armed_until = -math.inf                   # 操作员布防到什么时候（arm）：high 的能力只在这之前出现
        self.unavailable: dict[str, str] = {}          # capability_id → 下线的原因（测试口 capability.set）
        self.records: dict[str, dict[str, Any]] = {}
        self.holder: object | None = None              # 租约持有者：信封层的连接，这里只比是不是同一个
        self.lease_until = 0.0
        self.effects_mode = ("normal", 1.0)            # 测试口 effects.set
        self.on_action = lambda capability_id, args: None   # 测试模式：动作开始时布置假身体（effects.set deviate）
        self._sent: dict[str, Any] | None = None
        self._sent_at = -math.inf
        self._refresh(clock())
        self._caps_sent = self.capabilities()

    # ---- epoch、状态 ----

    def new_epoch(self, *, stop_code: str | None = None) -> str:
        """不拿锁：停止要立即作废 epoch。"""
        # 节拍可能在换代后、abort_all 拿到动作锁前结束动作。先记下被撤销的 epoch 和原因。
        if stop_code is None:
            self._stopped_epoch = None
        elif self._stopped_epoch is None:  # 重复停止保留首次撤销的原因
            self._stopped_epoch = (self.epoch, stop_code)
        self.epoch = f"{self.boot}.{next(self._n)}"
        return self.epoch

    def _stop_code(self, epoch: str) -> str | None:
        stopped = self._stopped_epoch
        return stopped[1] if stopped is not None and stopped[0] == epoch else None

    def epoch_end(self, epoch: str) -> tuple[str, str] | None:
        """动作所属 epoch 失效时，返回应上报的 (state, code)。"""
        if epoch == self.epoch:
            return None
        code = self._stop_code(epoch)
        return ("canceled", code) if code is not None else ("failed", "epoch_changed")

    def capabilities(self) -> list[dict[str, Any]]:
        """不拿锁（hello 在信封的线程里读）。描述符是 None 的不提供（导航还没给出地名表）。"""
        caps = []
        for cid, runner in list(self.runners.items()):
            d = runner.describe()
            if d is None:
                continue
            reason = self.unavailable_reason(cid)
            d["available"] = reason is None
            if reason is not None:
                d["unavailable_reason"] = reason
            caps.append(d)
        return caps

    # ---- 布防（omni-agent ADR-0004 限权：high 的能力要操作员布防，大脑再语音确认）----
    # 没布防时 high 的能力照样列在能力里，available 为假、原因是 NOT_ARMED；提交回 capability_not_armed。

    def armed(self, now: float | None = None) -> bool:
        """不拿锁。锁存时不算布防着。"""
        return (self.clock() if now is None else now) < self.armed_until and not self.latch.latched

    def arm(self, seconds: float) -> float:
        """操作员入口调（S-6）。到点自己撤；停止（锁存）、runtime 重启也撤。返回管到多久以后。"""
        with self.lock:
            self.armed_until = self.clock() + seconds
            log.warning("操作员布防：%s 这 %.0f s 内可以做", "、".join(self._high_titles()), seconds)
            self.capabilities_changed()
        return seconds

    def disarm(self, why: str = "操作员撤防") -> bool:
        """不拿锁（停止时调）：只改一个数，能力列表由下一拍推。返回原来是不是布防着。"""
        was, self.armed_until = self.clock() < self.armed_until, -math.inf
        if was:
            log.warning("撤防（%s）", why)
        return was

    def _high_titles(self) -> list[str]:
        return [d["title"] for d in (r.describe() for r in list(self.runners.values()))
                if d is not None and d["risk_class"] == HIGH]

    def unavailable_reason(self, cid: str) -> str | None:
        """能力暂时不能用的原因：测试口让它下线的，或者它自己报的（导航未定位等）；能用是 None。"""
        if cid in self.unavailable:
            return self.unavailable[cid]
        runner = self.runners.get(cid)
        if runner is not None and runner.describe() is None:
            return "还没准备好"
        reason = getattr(runner, "unavailable_reason", lambda: None)()
        if reason is None and getattr(runner, "risk", None) == HIGH and not self.armed():
            return NOT_ARMED   # high 没布防：照样列着、标不可用，大脑能照实说
        return reason

    def _refresh(self, now: float) -> None:
        """会随外部上下线的能力（导航）重新读一遍后端。拿着 lock 调（构造时除外）。"""
        for runner in self.runners.values():
            if hasattr(runner, "refresh"):
                runner.refresh(now)

    def capabilities_changed(self) -> None:
        """能力上下线、描述符变了就推 capabilities.changed（contracts/body）。拿着 lock 调。"""
        caps = self.capabilities()
        if caps != self._caps_sent:
            self._caps_sent = caps
            self.emit("capabilities.changed", {"capabilities": caps})

    def active(self) -> list[dict[str, Any]]:
        return [r for r in list(self.records.values()) if not r["terminal"]]

    def lease_live(self, now: float) -> bool:
        return self.holder is not None and now < self.lease_until

    def health(self, go2, now: float) -> list[str]:
        """身体不健康的原因：传感器、go2 节点报的故障；控制权不算。"""
        issues = readiness.issues(self.telemetry.snapshot(now), now)
        return issues + [b for b in self.ownership.blockers(go2, now) if b != NOT_OWNED and b not in issues]

    def ownership_reason(self) -> str | None:
        if self.ownership.owned:
            return None
        return "remote_control" if self.ownership.last_foreign else "not_handed_over"

    def blockers(self, go2, now: float) -> list[str]:
        found = self.health(go2, now)
        if not self.ownership.owned:
            found.append(self.ownership_reason())
        if self.latch.latched:
            found.append("stop_latched")
        if self.output.follow_pending() and not self.active():
            found.append("follow_stop_unconfirmed")
        phase = self.ownership.phase(go2)
        if phase in ("running", "recovering") and not self.active():
            found.append("go2_" + phase)   # 别人发起的技能还在做、或者正在保护蹲下
        return found

    def state(self) -> dict[str, Any]:
        """不拿锁（停止时也要能读）。"""
        now = self.clock()
        go2 = self.link.status()
        issues = self.health(go2, now)
        blockers = self.blockers(go2, now)
        live = self.lease_live(now)
        return {
            "contract": CONTRACT, "robot_id": self.config.robot_id, "boot": self.boot, "epoch": self.epoch,
            "lease": {"held": live, "remaining_s": round(max(0.0, self.lease_until - now), 2) if live else 0},
            "latch": dict(self.latch.state),
            "owned": self.ownership.owned, "ownership_reason": self.ownership_reason(),
            "ready": not issues, "issues": issues,
            "motion_ready": not blockers, "blockers": blockers,
            "stopped": readiness.stopped(self.telemetry.snapshot(now), now) and not self.output.moving()
                       and not self.output.follow_pending(),
            "posture": posture_of(go2 if self.ownership.fresh(go2, now) else None),   # 状态过期了就不知道
            "active_actions": [r["action_key"] for r in self.active()],
            "x": {"go2": None if go2 is None else go2.as_dict(self.ownership.reason(go2)),
                  "armed_s": round(self.armed_until - now, 1) if self.armed(now) else 0,
                  "ownership": self.ownership.state(), "gate": self.gate.state(),
                  "navigation": None if self.navigation is None else {
                      "backend": self.navigation.name,
                      "unavailable_reason": self.unavailable_reason(NavigateRunner.capability_id),
                      "moving": self.navigation.moving(),
                      "sample_age_s": round(min(now - self.navigation.sample().at, 1e6), 2)},
                  "camera": None if self.camera is None else self.camera.state()},
        }

    def changed(self, force: bool = False) -> None:
        """核心字段变了就推 state.changed：lease.remaining_s 的递减和诊断 x 不算；限频，锁存、控制权变化立即推。"""
        state = self.state()
        key = {k: v for k, v in state.items() if k not in ("lease", "x")}
        key["held"] = state["lease"]["held"]
        sent, now = self._sent, self.clock()
        if key == sent and not force:
            return
        urgent = force or sent is None or key["latch"] != sent["latch"] or key["owned"] != sent["owned"]
        if urgent or now - self._sent_at >= STATE_PERIOD_S:
            self._sent, self._sent_at = key, now
            self.emit("state.changed", state)

    # ---- 节拍 ----

    def tick(self) -> None:
        with self.lock:
            now = self.clock()
            self._observe()
            with self.lease_lock:
                if self.holder is not None and now >= self.lease_until:
                    self._lease_lost("expired")
            for r in self.active():
                runner = self.runners[r["capability_id"]]
                if now - r["accepted_mono"] > r["max_duration_s"]:
                    runner.abort(r, "timeout", self, state="failed")   # runtime 自己按 max_duration_s 判超时
                else:
                    runner.poll(r, self, now)
            self._refresh(now)
            self.capabilities_changed()
            self.changed()

    def _observe(self):
        go2 = self.link.status()
        was = self.ownership.owned
        if self.ownership.update(go2):
            # 即使操作员直接重选 AI 档，新会话也不能继承上一轮的租约和动作。
            self._takeover()
        late = self.ownership.take_late()
        if late not in (None, "stand") and not self._drives_request(late):
            self._undo_stray(late)
        if self.ownership.owned != was:
            self.changed(force=True)
        return go2

    def _drives_request(self, request: str) -> bool:
        """有没有还没结束的动作在等 go2 照这个请求做（技能等它的模式，走路、转向等进 AI 档）。"""
        return any(r.get("go2_mode") == request if isinstance(self.runners[r["capability_id"]], SkillRunner)
                   else request == "ai_agent" for r in self.active())

    def _undo_stray(self, request: str) -> None:
        """没回复的请求在它的动作结束以后才被 go2 照做，后面也没有别的请求排着：是我们发的，不是遥控接管；
        技能马上请求站立撤掉。进 AI 档不撤：没有速度命令（闸门关着）它不会动。"""
        if request == "ai_agent":
            log.info("没回复的 set_mode(ai_agent) 后来生效了，动作已经结束；闸门关着，不会动")
            return
        reply = self.output.mode("stand", safe=True)
        log.warning("没回复的 set_mode(%s) 在动作结束后才生效，请求站立撤掉：%s", request,
                    "已接受" if reply.accepted else reply.message)
        self.changed(force=True)

    def _takeover(self) -> None:
        """遥控、网页、命令行抢回控制（S-7）：作废 epoch 和租约、取消动作、出零、清导航的目标；不锁存、不做安全停止，
        不和操作员抢。通知导航后端收尾，PCT 只清自己的目标。"""
        self.new_epoch()
        with self.lease_lock:
            self.holder = None
        self.gate.close("ownership_lost")
        self.output.zero("ownership_lost")
        for r in self.active():
            self.runners[r["capability_id"]].abort(r, "ownership_lost", self)
        if self.navigation is not None:
            self.navigation.clear()   # 清不掉的仍是运动来源，租约、停止、解锁都会看到

    # ---- 租约（S-8）----

    def acquire(self, peer: object) -> dict[str, Any]:
        with self.lease_lock:
            if self.latch.latched:
                raise Reply("stop_latched")
            now = self.clock()
            if self.holder is not None:
                if self.lease_live(now):
                    raise Reply("lease_held", "别的连接持有租约")
                self._lease_lost("expired")
                if self.latch.latched:
                    raise Reply("stop_latched")
            self.new_epoch()
            self.holder, self.lease_until = peer, now + self.config.lease_ttl_s
            self.changed(force=True)
            return {"epoch": self.epoch, "ttl_s": self.config.lease_ttl_s}

    def _check_holder(self, peer: object, epoch: Any) -> None:
        if peer is not self.holder:
            raise Reply("not_lease_holder")
        if epoch != self.epoch:
            raise Reply("stale_epoch")

    def renew(self, peer: object, epoch: Any) -> dict[str, Any]:
        with self.lease_lock:
            self._check_holder(peer, epoch)
            now = self.clock()
            if not self.lease_live(now):
                raise Reply("stale_lease")
            self.lease_until = now + self.config.lease_ttl_s
            return {"remaining_s": self.config.lease_ttl_s}

    def release(self, peer: object, epoch: Any) -> dict[str, Any]:
        with self.lease_lock:
            self._check_holder(peer, epoch)
            self._lease_lost("released")
            return {}

    def disconnected(self, peer: object) -> None:
        with self.lease_lock:
            if peer is self.holder:
                self._lease_lost("holder_disconnected")

    def _lease_lost(self, why: str) -> None:
        """有动作在执行或运动来源在动就停止并锁存；空闲就只作废 epoch（S-8）。调用方拿着 lease_lock。"""
        self.holder = None
        if self.active() or self.moving_sources():
            self.latch.trip("lease_" + why)
            # holder 已撤销。由 stop 统一切换 epoch，避免本拍先把导航报成 epoch_changed。
            self.gate.close("lease_" + why)      # 不等驱动返回，停速度交给停止线程（S-9）
            self.request_stop("lease_" + why, "lease_expired")
        else:
            self.new_epoch()
            self.changed(force=True)

    # ---- runner 用的 ----

    def request_mode(self, mode: str, safe: bool = False):
        return self.output.mode(mode, safe=safe)

    def shows_requests(self, go2) -> bool:
        return self.output.shows_requests(go2)

    def drive(self, record, command, now, command_age_s=0.0):
        return self.output.velocity(record["action_key"], command, self.epoch, now, command_age_s)

    def halt(self, now, reason="halt"):
        self.output.zero(reason, now)

    def allow_relay(self, record, now) -> None:
        """这个动作的后端可以逐条直通到下一拍（safety/output.py）。"""
        self.output.allow_relay(record["action_key"], now)

    def relaying(self, record, now) -> bool:
        return self.output.relaying(record["action_key"], now)

    def _relay_velocity(self, vx: float, vy: float, wz: float, stamp: float) -> None:
        """交给导航后端的 sink（navigation/backend.py「逐条直通」）：在后端的回调线程里被调。不拿 body.lock（节拍
        拿着它跑一整拍），只过 output 的锁和闸门；没有许可时什么都不发。"""
        now = self.clock()
        age = now - stamp
        if -RELAY_AHEAD_S <= age < 0:
            age = 0.0
        self.output.relay((vx, vy, wz), self.epoch, now, age)

    def update(self, record: dict[str, Any], **fields: Any) -> None:
        before = record.get("state")
        record.update(fields)
        state = record.get("state")
        if state == before:
            return
        if state in ("executing", "canceling"):
            self.emit("action.state", {"action_key": record["action_key"],
                                       "state": "running" if state == "executing" else "canceling"})
        elif state in TERMINAL and not record["terminal"]:
            self._end(record)

    def progress(self, record: dict[str, Any], progress: dict[str, Any]) -> None:
        """执行中的进度（action.state 带 progress）；runner 自己限频，契约上限 5 Hz。"""
        if not record["terminal"] and record.get("state") == "executing":
            self.emit("action.state", {"action_key": record["action_key"], "state": "running", "progress": progress})

    def _holding_motion(self, go2) -> bool:
        """go2 停在会一直动的保持模式里（招手），最后请求它的是我们：没有新命令它不会停（S-2）。
        已经请求了站立（取消、安全停止）就不算：放下前腿是过渡，和别的过渡一样；站立没回复还不算请求到了。"""
        e = self.ownership.expectation
        while e is not None and e.unconfirmed:
            e = e.previous
        return (self.ownership.owned and go2 is not None and go2.mode in KEEPS_MOVING
                and e is not None and e.request == go2.mode)

    def _skill_running_on(self, go2) -> bool:
        """go2 还在做我们最后请求的那个会自己结束的技能（空翻、前跳、比心），不管动作记录结束没有：空翻做到一半
        取消不了（safety/output.py 不发站立），记录结束了狗还在空中，落地后还要走 2 s 才站好（S-2）。
        已经请求了站立的不算（前跳取消后 go2 把这一跳做完，和别的收尾一样是过渡）；比心、跳舞例外：站立只是排在
        后面，go2 要把它做完（最长 17 s、22 s），这段时间照实算还在动。狗归我们的时候 go2 在这两个模式里，只能是
        我们请求的（别人请求的是外来切换，早就不归我们了）。"""
        if self.ownership.owned and go2 is not None and go2.mode in LONG_FINITE_MODES:
            return True
        e = self.ownership.expectation
        while e is not None and e.unconfirmed:
            e = e.previous
        if not (self.ownership.owned and go2 is not None and e is not None and e.request in FINITE_MODES):
            return False
        return go2.mode == e.request or self.ownership.phase(go2) == "running"

    def _halted(self, r: dict[str, Any]) -> bool:
        """这个动作启动的运动来源都停下了没有：速度出零了；技能没在 go2 上接着做（遥控接手的不算我们的）。"""
        if "halted" in r:
            return r["halted"]
        if not isinstance(self.runners[r["capability_id"]], SkillRunner):
            return not self.output.moving()
        go2 = self.link.status()
        if self._holding_motion(go2) or self.ownership.unresolved(r.get("go2_mode")):
            return False   # 还在动，或者开头那次请求没回复、随时可能被照做
        return not (self.ownership.owned and go2 is not None and self.ownership.phase(go2) == "running"
                    and self.ownership.expectation is not None
                    and self.ownership.expectation.request == r.get("go2_mode"))

    def _end(self, r: dict[str, Any]) -> None:
        r["terminal"] = True
        if self.gate.action_key == r["action_key"]:
            self.gate.close("action_" + r["state"])
        if r["code"] == "ownership_lost":
            r["state"] = "canceled"          # 遥控抢回控制算取消（contracts/body）
        r["message"] = {"turn_timeout": "转向超时", "walk_timeout": "走路超时",
                        "walk_entry_timeout": "等不到进入走路"}.get(r["code"], r.get("message", ""))
        if r.get("timeout_detail") and r["code"] == "turn_timeout":
            r["message"] += f"：{r['timeout_detail']}"       # 卡在哪一步（motion.py）
        if r["code"] in ("turn_timeout", "walk_timeout", "walk_entry_timeout"):
            r["code"] = "timeout"
        r["halted"] = self._halted(r)
        r["result"] = {"effects": self.effects(r)}
        r["finished_wall"] = wall()
        self.emit("action.end", {"action_key": r["action_key"], "capability_id": r["capability_id"],
                                 "state": r["state"], "code": r["code"], "halted": r["halted"],
                                 "result": r["result"], "message": r["message"]})
        self.on_action(None, None)
        self.changed(force=True)
        ended = [k for k, v in list(self.records.items()) if v["terminal"]]
        for k in ended[:-KEEP_ENDED]:
            self.records.pop(k, None)

    # ---- 效果核验（contracts/body「效果核验」）----

    def effects(self, r: dict[str, Any]) -> list[dict[str, Any]]:
        open_loop = self.effects_mode[0] == "open_loop"
        runner, args = self.runners[r["capability_id"]], r["filled"]
        if hasattr(runner, "effects"):
            return runner.effects(r, open_loop)
        if isinstance(runner, SkillRunner):
            target, reading = runner.skill.posture, POSTURES.get(r.get("final_mode") or "")
            e = {"effect": runner.skill.effect, "target": {"posture": target}}
            if open_loop or reading is None:
                return [dict(e, verdict="unverified", evidence=[{"source": "set_mode_reply", "closed_loop": False}])]
            return [dict(e, verdict="verified" if reading == target else "contradicted",
                         evidence=[{"source": "go2_status", "closed_loop": True, "measured": {"posture": reading}}])]
        if r["capability_id"] == "rotate_relative":
            sign = -1.0 if args["direction"] == "clockwise" else 1.0
            reading = round(math.degrees(r.get("actual_angle_rad", 0.0)) * sign, 1)
            target, tol, field, source = float(args["angle_deg"]), HEADING_TOLERANCE_DEG, "angle_deg", "body_imu"
            closed = not open_loop
        else:
            reading, source = round(r.get("traveled_m", 0.0), 3), r.get("distance_source", "commanded_velocity")
            target, tol, field = float(args["distance_m"]), DISTANCE_TOLERANCE_M, "distance_m"
            closed = not open_loop and source in CLOSED_LOOP_DISTANCE
        e = {"effect": runner.describe()["expected_effects"][0], "target": {field: target}, "tolerance": {field: tol}}
        if not closed:   # 只知道下发了多少速度（横移、没有步幅反馈）：开环，只能是 unverified
            return [
                dict(
                    e,
                    verdict="unverified",
                    evidence=[{"source": "commanded_velocity", "closed_loop": False, "measured": {field: reading}}],
                )
            ]
        return [dict(e, verdict="verified" if abs(reading - target) <= tol else "contradicted",
                     evidence=[{"source": source, "closed_loop": True, "measured": {field: reading}}])]

    # ---- 动作 ----

    def record(self, r: dict[str, Any]) -> dict[str, Any]:
        ended = r["terminal"] and "result" in r
        state = r["state"] if ended else {"executing": "running", "canceling": "canceling"}.get(r["state"], "accepted")
        return {"action_key": r["action_key"], "capability_id": r["capability_id"], "epoch": r["epoch"],
                "args": r["args"], "state": state, "code": r["code"] if ended else None,
                "halted": r["halted"] if ended else None, "result": r["result"] if ended else None,
                "message": r.get("message", "") if ended else "", "accepted_at": r["accepted_wall"],
                "finished_at": r["finished_wall"] if ended else None}

    def submit(self, peer: object, args: dict[str, Any]) -> dict[str, Any]:
        """检查顺序：同 key（幂等）→ 锁存 → 持有者 → epoch → 租约 → 能力 → 可用、布防 → 控制权和身体 → 参数 → 互斥。"""
        key, cid, epoch, body = (
            args.get("action_key"),
            args.get("capability_id"),
            args.get("epoch"),
            args.get("args", {}),
        )
        if not isinstance(key, str) or not KEY.match(key) or not isinstance(cid, str):
            raise Reply("bad_request", "action_key、capability_id 要是字符串")
        with self.lock:
            old = self.records.get(key)
            if old is not None:
                if (old["capability_id"], old["args"]) != (cid, body):
                    raise Reply("action_key_reused", "这个 key 用过，请求体不同")
                return {"action_key": key, "state": self.record(old)["state"]}
            if self.latch.latched:
                raise Reply("stop_latched")
            if peer is not self.holder:
                raise Reply("not_lease_holder")
            if epoch != self.epoch:
                raise Reply("stale_epoch")
            now = self.clock()
            if not self.lease_live(now):
                raise Reply("stale_lease")
            runner = self.runners.get(cid)
            if runner is None:
                raise Reply("unsupported_capability", f"没有能力 {cid}")
            self._refresh(now)
            reason = self.unavailable_reason(cid)
            if reason is not None:   # 这只狗关掉的（skills_off）先说它的原因；只差布防的回 capability_not_armed
                raise Reply("capability_not_armed" if reason == NOT_ARMED else "unavailable", reason)
            blockers = self.blockers(self._observe(), now)
            if blockers:
                raise Reply("blocked", "身体现在不能动", blockers=blockers)
            descriptor = runner.describe()
            filled, bad = check_args(descriptor["input_schema"], body)
            if bad:
                raise Reply("invalid_args", bad)
            if self.active():
                raise Reply("busy", "已有动作在执行")
            r = {"action_key": key, "capability_id": cid, "epoch": epoch, "args": body, "filled": filled,
                 "state": "accepted", "terminal": False, "code": None, "accepted_mono": now,
                 "accepted_wall": wall(), "max_duration_s": float(descriptor["max_duration_s"])}
            self.records[key] = r
            self.on_action(cid, filled)
            try:
                runner.start(r, dict(filled), self)
            except RuntimeRejected as e:
                del self.records[key]
                self.on_action(None, None)
                code = REJECTIONS.get(e.code, "blocked")
                raise Reply(code, e.code, **({"blockers": [e.code]} if code == "blocked" else {})) from None
            self.changed(force=True)
            return {"action_key": key, "state": "accepted"}

    def cancel(self, peer: object, key: Any) -> dict[str, Any]:
        with self.lock:
            if peer is not self.holder:
                raise Reply("not_lease_holder")
            r = self.records.get(key) if isinstance(key, str) else None
            if r is None:
                raise Reply("bad_request", "没有这个动作")
            if not r["terminal"]:
                try:
                    self.runners[r["capability_id"]].cancel(r, "brain_cancel", self)
                except NotInterruptible as e:
                    # 这个阶段停不下来（空翻在空中、比心 / 跳舞要做完）：什么都不发、动作不结束，照实回大脑
                    log.warning("取消 %s（%s）：%s，最长还要 %.1f s", key, r["capability_id"], e.message, e.remaining_s)
                    raise Reply("not_interruptible", e.message, remaining_s=e.remaining_s) from None
            return {"action_key": key, "state": self.record(r)["state"]}

    def get(self, key: Any) -> dict[str, Any]:
        r = self.records.get(key) if isinstance(key, str) else None
        if r is None:
            raise Reply("bad_request", "没有这个动作")
        return self.record(r)

    def list(self) -> list[dict[str, Any]]:
        return [self.record(r) for r in list(self.records.values())]

    # ---- 停止要用的（server.py 按 S-3 的顺序调，各步有时限）----

    def abort_all(self, code: str) -> None:
        self.disarm("停止")   # 停止过后不留着布防：解锁以后要再布防一次
        with self.lock:
            for r in self.active():
                self.runners[r["capability_id"]].abort(r, self._stop_code(r["epoch"]) or code, self)

    def safe_stop(self) -> str:
        """Go2 的本体安全停止：零速后站立，不直接趴下。返回失败原因，成功是空串。
        遥控在操作员手里时不发（S-7），已经站着、趴着、坐着不动的不再动它。"""
        self.output.zero("safe_stop")
        go2 = self.link.status()
        if not self.ownership.owned or go2 is None or go2.protective_crouch:
            return ""
        if (go2.mode in ("passive", "stand", "crouch", "sit") and self.ownership.phase(go2) != "running"
                and not self.ownership.unresolved() and self.output.shows_requests(go2)):
            return ""   # 有没回复的请求时照样请求站立：go2 按顺序处理，这次的回复也给那次定案
        reply = self.output.mode("stand", safe=True)
        if reply.message == FLIP_IN_FLIGHT:
            return "go2 正在空翻，空中不发站立（落地后它自己回站立）；这一步没做"
        if reply.accepted and go2.mode in LONG_FINITE_MODES:
            return f"go2 要把 {go2.mode} 做完才站立（站立已经排上，最长还要二十来秒）；现在还没停"
        return "" if reply.accepted else f"go2 没接受站立：{reply.message}"

    def sources(self) -> list[str]:
        """登记的运动来源（S-2），停止按这个顺序逐个停；测试口 sources.list 读它。"""
        return (list(SOURCES) + (["follow"] if FollowRunner.capability_id in self.runners else [])
                + (["navigation"] if self.navigation is not None else []))

    def stop_navigation(self) -> int:
        """停导航这个运动来源：投递清目标（S-2、S-3），回请求序号，清没清掉看 navigation.confirmed()。
        不拿锁、不调后端（S-4）：后端卡住由停止这一步的时限兜底。"""
        return 0 if self.navigation is None else self.navigation.clear()

    def moving_sources(self) -> list[str]:
        """登记的运动来源里还在动的（S-2）：速度（最后发出去的不是零）、我们发起的技能还在过渡或执行，
        动作记录结束了、go2 还停在我们要的招手 / 直立 / 倒立里，或者还在做我们要的空翻（不看记录：记录结束不等于
        运动来源停了），没回复的
        set_mode：没有动作在等它，go2 随时可能照做（进 AI 档、站着时的站立不会动，不算），以及导航后端
        还持有目标或还在出速度（同样不看记录）。"""
        go2 = self.link.status()
        moving = ["velocity"] if self.output.moving() else []
        if self.output.follow_pending():
            moving.append("follow")
        if (any(isinstance(self.runners[r["capability_id"]], SkillRunner) for r in self.active())
                or self._holding_motion(go2) or self._skill_running_on(go2)):
            moving.append("skill")
        if any(request != "ai_agent" and not (request == "stand" and go2 is not None and go2.mode == "stand")
               and not self._drives_request(request) for request in self.ownership.unanswered()):
            moving.append("unanswered_set_mode")
        if self.navigation is not None and self.navigation.moving():   # 读快照；后端没响应按在动算
            moving.append("navigation")
        return moving

    def unlock_check(self) -> str:
        """操作员解锁前的本体检查（S-6）：不健康、还有运动来源在动就拒绝。返回拒绝原因。"""
        with self.lock:
            now = self.clock()
            issues = self.health(self.link.status(), now)
            if issues:
                return "身体检查不过：" + "、".join(issues)
            moving = self.moving_sources()
            if moving:
                return "还有运动来源在动：" + "、".join(moving)
            return ""
