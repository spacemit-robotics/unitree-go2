# SPDX-License-Identifier: Apache-2.0
"""A cancellable body action. Selection, tracking and avoidance stay on Go2."""
from ..errors import RuntimeRejected
from ..safety import readiness


class FollowRunner:
    capability_id = "follow_person"
    risk = "elevated"

    def __init__(self, link):
        self.link = link

    def describe(self):
        return {
            "capability_id": self.capability_id, "version": "1", "kind": "motion",
            "title": "开启跟随", "description": "使用双目相机持续跟随画面中的人，直到取消。可能重新选人。",
            "input_schema": {"type": "object", "properties": {}, "additionalProperties": False},
            "risk_class": self.risk, "resumable": False, "max_duration_s": 300,
            "operator_checks": ["前后有足够空间，遥控器可接管"],
            "expected_effects": ["x-person-follow"],
        }

    def unavailable_reason(self):
        status = self.link.status()
        if status and (status.follow_busy or status.navigation_enabled):
            return "请先退出导航并关闭占用双目的导航程序"
        if not status or not status.follow_ready:
            return "双目跟随服务未就绪"
        if not status.ai_agent_enabled or not status.follow_ticket:
            return "请先切入 AI 档"
        return None

    def start(self, record, parameters, service):
        now, status = service.clock(), self.link.status()
        if not service.ownership.drives(status) or not status.follow_ticket:
            raise RuntimeRejected("ai_control_unconfirmed")
        if not readiness.stopped(service.telemetry.snapshot(now), now):
            raise RuntimeRejected("robot_still_moving")
        record.update(ticket=status.follow_ticket, entered=False)
        service.gate.open_for(record["action_key"], record["epoch"])
        service.update(record, state="executing")

    def poll(self, record, service, now):
        if record["state"] == "canceling":
            halted = not service.output.follow_pending() and readiness.stopped(service.telemetry.snapshot(now), now)
            if halted or now - record["cancel_at"] >= 1.5:
                service.update(record, state=record["end_state"], code=record["end_code"],
                               finished_at=now, halted=halted)
            return
        if end := service.epoch_end(record["epoch"]):
            self.abort(record, end[1], service, state=end[0])
            return
        status = self.link.status()
        elapsed = now - record["accepted_mono"]
        if status and status.follow_agent and status.follow_ticket == record["ticket"]:
            record["entered"] = True
        if elapsed >= record["max_duration_s"] - 2 or (not record["entered"] and elapsed > 1.5):
            self._withdraw(record, "timeout", service, "failed")
            return
        if (status is None or not service.lease_live(now) or service.health(status, now)
                or (record["entered"] and not status.follow_agent)):
            self._withdraw(record, "follow_unavailable", service, "failed")
            return
        reason = service.output.follow(record, service.epoch, service.lease_until, now)
        if reason:
            self._withdraw(record, reason, service, "failed")

    def _withdraw(self, record, reason, service, state):
        if record["state"] == "canceling":
            return
        service.gate.close(reason)
        service.halt(service.clock(), reason)
        service.update(record, state="canceling", cancel_at=service.clock(), end_state=state, end_code=reason)

    def cancel(self, record, reason, service):
        self._withdraw(record, reason, service, "canceled")

    def abort(self, record, code, service, state="canceled"):
        # Stop and operator takeover must not wait for the camera process to exit.
        service.gate.close(code)
        service.halt(service.clock(), code)
        now = service.clock()
        halted = not service.output.follow_pending() and readiness.stopped(service.telemetry.snapshot(now), now)
        service.update(record, state=state, code=code, finished_at=now, halted=halted)

    def effects(self, record, open_loop):
        # An active session alone does not establish that a person was followed.
        return [{"effect": "x-person-follow", "verdict": "unverified", "evidence": []}]
