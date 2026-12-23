# SPDX-License-Identifier: Apache-2.0
"""follow_person：开启和结束运控自带的双目跟随。选人、跟踪、避障、丢失后重新找人都沿用原来的，这里不改。

运控只在收到带票据的续期时跟随。票据在取消、遥控接管、断联后轮换，旧的续期和速度不会再生效。
速度经本体的闸门限幅后带着原来的观测时间交回运控，运控再核对一遍时效。
"""
from ..config import Follow
from ..errors import RuntimeRejected
from ..safety import readiness
from .motion import WALK_ENTRY_TIMEOUT_S, request_walk

ENTER_S = 1.5       # 运控这么久没有确认进入跟随就算没启动
HALT_S = 1.5        # 结束后等运控撤销、机身停稳最多这么久，等不到照实报 halted 为假，大脑会升级为停止
MARGIN_S = 2.0      # 到时长上限前留给收尾的时间，不让 body.py 按超时处理


class FollowRunner:
    capability_id = "follow_person"

    def __init__(self, link, settings=Follow()):
        self.link, self.settings = link, settings

    def describe(self):
        return {
            "capability_id": self.capability_id, "version": "1", "kind": "motion",
            "title": "开启跟随", "description": "使用双目相机持续跟随画面中的人，直到用户让停。跟丢后可能跟上别人。",
            "input_schema": {"type": "object", "properties": {}, "additionalProperties": False},
            "risk_class": self.settings.risk_class, "resumable": False,
            "max_duration_s": self.settings.max_duration_s,
            "operator_checks": ["前后有足够空间，遥控器可接管"],
            "expected_effects": ["x-person-follow"],
        }

    def unavailable_reason(self):
        status = self.link.status()
        if status and (status.follow_busy or status.navigation_enabled):
            return "请先退出导航，并关闭占用双目相机的导航程序"
        if not status or not status.follow_ready:
            return "双目跟随还没准备好"
        return None

    def start(self, record, parameters, service):
        now, status = service.clock(), self.link.status()
        phase = service.ownership.phase(status)
        if phase in (None, "running", "recovering"):
            raise RuntimeRejected("skill_" + phase if phase else "go2_status_missing")
        if not readiness.stopped(service.telemetry.snapshot(now), now):
            raise RuntimeRejected("robot_still_moving")
        # 坐下、站起、打招呼之后运控不在 AI 档，和走路一样先切回去，再用新发的票据
        request_walk(service, status)
        record.update(ticket=0, requested_at=now, entered=False, closing=None)
        service.gate.open_for(record["action_key"], record["epoch"])
        service.update(record, state="executing")

    def poll(self, record, service, now):
        if closing := record["closing"]:
            halted = self._halted(record, service, now)
            if halted or now - closing["since"] >= HALT_S:
                self._end(record, service, now, closing["state"], closing["code"], halted)
            return
        if end := service.epoch_end(record["epoch"]):
            self.abort(record, end[1], service, state=end[0])
            return
        status = self.link.status()
        if not record["ticket"] and not self._granted(record, status, service, now):
            return
        elapsed = now - record["accepted_mono"]
        if status and status.follow_agent and status.follow_ticket == record["ticket"]:
            record["entered"] = True
        if elapsed >= record["max_duration_s"] - MARGIN_S:
            self._close(record, service, "succeeded", "completed")   # 跟随没有终点，到上限自己收尾，不算没办成
        elif not record["entered"] and now - record["granted_at"] > ENTER_S:
            self._close(record, service, "failed", "timeout")
        elif (status is None or not service.lease_live(now) or service.health(status, now)
                or (record["entered"] and not status.follow_agent)):
            self._close(record, service, "failed", "follow_unavailable")
        elif reason := service.output.follow(record, service.epoch, service.lease_until, now):
            self._close(record, service, "failed", reason)

    def _granted(self, record, status, service, now):
        """等运控进到 AI 行走并发票据；这期间不发跟随命令。"""
        if status is None or not service.lease_live(now) or service.health(status, now):
            self._close(record, service, "failed", "follow_unavailable")
        elif service.ownership.drives(status) and status.follow_ticket:
            record.update(ticket=status.follow_ticket, granted_at=now)
            return True
        elif now - record["requested_at"] > WALK_ENTRY_TIMEOUT_S:
            self._close(record, service, "failed", "walk_entry_timeout")
        return False

    def cancel(self, record, reason, service):
        if not record["closing"]:
            self._close(record, service, "canceled", reason)

    def abort(self, record, code, service, state="canceled"):
        """停止和遥控接管：马上撤销并结束，不等机身停稳。跟随撤销了就算停下，机身之后归遥控，再动也不是我们的。"""
        self._withdraw(service, code)
        self._end(record, service, service.clock(), state, code, not service.moving_sources())

    def effects(self, record, open_loop):
        # 会话开着不等于真的跟上了人
        return [{"effect": "x-person-follow", "verdict": "unverified", "evidence": []}]

    # ---- 收尾 ----

    def _withdraw(self, service, reason):
        service.gate.close(reason)
        service.halt(service.clock(), reason)

    def _close(self, record, service, state, code):
        self._withdraw(service, code)
        record["closing"] = {"state": state, "code": code, "since": service.clock()}
        if state == "canceled":
            service.update(record, state="canceling")

    def _halted(self, record, service, now):
        if not record["ticket"]:   # 还没跟起来，起身途中也算停住，和走路一样
            return not service.moving_sources()
        return not service.output.follow_pending() and readiness.stopped(service.telemetry.snapshot(now), now)

    def _end(self, record, service, now, state, code, halted):
        if state == "succeeded" and not halted:   # body/1：succeeded 必须 halted
            state, code = "failed", "cancel_timeout"
        message = ""
        if state == "failed":                     # 相机、模型起不来的原因由运控的跟随服务报
            message = self.link.follow_error(record["accepted_mono"]) or (
                "双目跟随中断了" if record["entered"] else "双目跟随没有启动")
        service.update(record, state=state, code=code, finished_at=now, halted=halted, message=message)
