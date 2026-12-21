"""body/1 的核心对着假 go2 跑：租约、提交的检查顺序、动作和效果核验、接管、锁存。时钟和假 go2 一起推。"""

import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from go2_runtime.actions.skills import UPRIGHT_HOLD_S, WAVE_HOLD_S
from go2_runtime.body import NOT_ARMED, Body, Reply
from go2_runtime.config import parse
from go2_runtime.go2.fake import FakeGo2
from go2_runtime.go2.link import ModeReply
from go2_runtime.safety.latch import UNLATCHED, Latch, write_state
from go2_runtime.safety.readiness import FakeTelemetry


class Clock:
    def __init__(self, now):
        self.now = now

    def __call__(self):
        return self.now


class BodyCase(unittest.TestCase):
    RAW: dict = {}                            # 子类加的配置项
    AI_GAIT = "free_walk"                     # 这版 go2 的 AI 档跑哪个步态

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.config = parse({"socket": str(self.dir / "body.sock"), "state_dir": str(self.dir / "state"), **self.RAW})
        write_state(self.config.latch_file, dict(UNLATCHED))
        self.clock, self.go2 = Clock(100.0), FakeGo2(now=100.0, ai_gait=self.AI_GAIT)
        self.telemetry = FakeTelemetry(localized=False).follow(self.go2)
        self.telemetry.strides = True
        self.events, self.stops = [], []
        self.navigator = self.make_navigator()
        self.body = Body(self.config, self.go2, self.telemetry, navigator=self.navigator, clock=self.clock,
                         navigation_threaded=False, emit=lambda name, data: self.events.append((name, data)),
                         request_stop=lambda reason, code: self.stops.append((reason, code)))
        self.brain = object()                 # 租约持有者
        self.renewing = True
        self.go2.set_mode("ai_agent")         # 操作员把狗交给大脑
        self.advance(1.3)

    def make_navigator(self):
        return None

    def before_tick(self):
        """每拍之前（导航后端的线程按模拟时钟推一轮）。"""

    def advance(self, dt, step=0.05):
        """假 go2 和时钟一起走，像节拍线程那样 tick；大脑照常续租。"""
        while dt > 1e-9:
            d = min(step, dt)
            self.clock.now += d
            self.go2.advance(d)
            self.before_tick()
            self.body.tick()
            if self.renewing and self.body.holder is self.brain:
                self.body.renew(self.brain, self.body.epoch)
            dt -= d

    def acquire(self):
        return self.body.acquire(self.brain)["epoch"]

    def submit(self, cid, key="a1", **args):
        if self.body.holder is not self.brain:
            self.acquire()
        return self.body.submit(self.brain, {"action_key": key, "capability_id": cid, "epoch": self.body.epoch,
                                             "args": args})

    def until_end(self, key="a1", limit=40.0):
        waited = 0.0
        while not self.body.records[key]["terminal"] and waited < limit:
            self.advance(0.05)
            waited += 0.05
        return self.body.get(key)

    def rejected(self, code, fn, *args, **kwargs):
        with self.assertRaises(Reply) as e:
            fn(*args, **kwargs)
        self.assertEqual(e.exception.code, code, e.exception.message)
        return e.exception

    def ends(self):
        return [d for n, d in self.events if n == "action.end"]


class StateTests(BodyCase):
    def test_handed_over_body_is_ready_and_offers_the_whitelist(self):
        state = self.body.state()
        self.assertEqual((state["contract"], state["owned"], state["motion_ready"], state["blockers"]),
                         ("body/1", True, True, []))
        self.assertEqual(state["lease"], {"held": False, "remaining_s": 0})
        caps = {c["capability_id"]: c for c in self.body.capabilities()}
        # deploy 的 go2.toml 快脑白名单用的就是这几个 id
        # 前六个是 deploy 的 go2.toml 快脑白名单用的 id；其余是 go2 自己的技能（没有 standard_id）。
        # 直立、倒立、空翻是 high：列着，操作员没布防时不可用
        high = {"handstand", "leggedstand", "backflip", "forward_flip", "right_flip"}
        self.assertEqual(set(caps), {"move_relative", "rotate_relative", "stand", "sit", "lie_down", "wave",
                                     "forward_jump", "heart", "dance"} | high)
        self.assertEqual(caps["rotate_relative"]["input_schema"]["properties"]["angle_deg"]["maximum"], 360)
        self.assertTrue(all(c["kind"] == "motion" for c in caps.values()))
        self.assertEqual({cid for cid, c in caps.items() if not c["available"]}, high)

    def test_not_handed_over_until_the_operator_selects_ai(self):
        go2 = FakeGo2(now=0.0)
        body = Body(self.config, go2, FakeTelemetry(localized=False), clock=lambda: go2.now)
        body.tick()
        state = body.state()
        self.assertEqual((state["owned"], state["ownership_reason"]), (False, "not_handed_over"))
        self.assertIn("not_handed_over", state["blockers"])

    def test_state_changed_is_pushed_at_once_for_latch_and_ownership(self):
        self.events.clear()
        self.go2.set_mode("passive")          # 遥控抢回控制
        self.advance(0.3)
        owned = [d["owned"] for n, d in self.events if n == "state.changed"]
        self.assertIn(False, owned)


class PostureStateTests(BodyCase):
    """本体状态上报姿势。"""

    def test_state_reports_the_posture_of_the_current_mode(self):
        self.assertEqual(self.body.state()["posture"], "standing")          # 交到大脑手里：走路档
        for mode, posture in (("passive", "lying"), ("stand", "standing"), ("crouch", "lying"), ("sit", "sitting")):
            with self.subTest(mode=mode):
                self.go2.set_mode(mode)
                self.advance(4.0)
                self.assertEqual((self.go2.status().mode, self.body.state()["posture"]), (mode, posture))

    def test_posture_change_is_pushed(self):
        self.events.clear()
        self.go2.set_mode("passive")                                        # 操作员让狗趴下
        self.advance(1.5)
        pushed = [d["posture"] for n, d in self.events if n == "state.changed"]
        self.assertEqual(pushed[-1], "lying")

    def test_unknown_when_the_status_is_stale_or_the_mode_has_no_posture(self):
        from go2_runtime.actions.skills import posture_of
        self.assertIsNone(posture_of(None))
        status = self.go2.status()
        for mode in ("backflip", "handstand", "forward_jump", "unknown"):
            self.assertIsNone(posture_of(type("S", (), {"mode": mode, "protective_crouch": False})()), mode)
        self.assertEqual(posture_of(type("S", (), {"mode": "free_walk", "protective_crouch": True})()), "lying")
        self.go2.silent = True                                              # go2 节点不发状态了
        self.clock.now += 5.0
        self.assertIsNone(self.body.state()["posture"])
        self.assertIsNotNone(status)


class LeaseTests(BodyCase):
    def test_acquire_renew_release(self):
        epoch = self.acquire()
        self.rejected("lease_held", self.body.acquire, object())
        self.rejected("not_lease_holder", self.body.renew, object(), epoch)
        self.rejected("stale_epoch", self.body.renew, self.brain, "x")
        self.assertEqual(self.body.renew(self.brain, epoch), {"remaining_s": 2.0})
        self.body.release(self.brain, epoch)
        self.assertNotEqual(self.body.epoch, epoch)
        self.assertIsNone(self.body.holder)

    def test_idle_expiry_only_changes_the_epoch(self):
        epoch = self.acquire()
        self.renewing = False
        self.advance(2.2)
        self.assertIsNone(self.body.holder)
        self.assertNotEqual(self.body.epoch, epoch)
        self.assertEqual(self.stops, [])

    def test_unexpected_epoch_change_still_fails(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        self.advance(0.5)
        self.body.new_epoch()
        self.advance(0.1)
        end, = self.ends()
        self.assertEqual((end["state"], end["code"], end["halted"]), ("failed", "epoch_changed", True))

    def test_repeated_stop_does_not_replace_the_first_reason_or_affect_the_next_lease(self):
        self.submit("rotate_relative", direction="clockwise", angle_deg=90)
        self.body.release(self.brain, self.body.epoch)
        self.body.new_epoch(stop_code="lease_expired")
        self.body.new_epoch(stop_code="stop")
        self.body.abort_all("stop")
        self.assertEqual(self.body.get("a1")["code"], "lease_expired")

        self.body.latch.clear()
        self.submit("rotate_relative", key="a2", direction="clockwise", angle_deg=90)
        self.body.latch.trip("operator")
        self.body.new_epoch(stop_code="stop")
        self.body.tick()
        self.assertEqual(self.body.get("a2")["code"], "stop")

    def test_expiry_while_moving_closes_the_gate_and_asks_for_a_stop(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        self.advance(1.0)
        self.renewing = False
        self.advance(2.2)
        self.assertEqual(self.stops, [("lease_expired", "lease_expired")])
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))

    def test_disconnect_while_idle_does_not_stop(self):
        self.acquire()
        self.body.disconnected(self.brain)
        self.assertIsNone(self.body.holder)
        self.assertEqual(self.stops, [])


class SubmitTests(BodyCase):
    def test_check_order(self):
        epoch = self.acquire()
        submit = lambda **kw: self.body.submit(kw.pop("peer", self.brain), {  # noqa: E731
            "action_key": kw.pop("key", "k"), "capability_id": kw.pop("cid", "sit"), "epoch": kw.pop("epoch", epoch),
            "args": kw})
        self.rejected("not_lease_holder", submit, peer=object())
        self.rejected("stale_epoch", submit, epoch="old")
        self.rejected("unsupported_capability", submit, cid="moonwalk")
        self.rejected("capability_not_armed", submit, cid="backflip")   # high：操作员没布防
        self.body.unavailable["sit"] = "test"
        self.rejected("unavailable", submit)
        del self.body.unavailable["sit"]
        self.rejected("invalid_args", submit, cid="move_relative", direction="up")
        self.rejected("invalid_args", submit, cid="move_relative", direction="forward", distance_m=5)
        self.rejected("invalid_args", submit, cid="sit", speed=1)
        self.assertEqual(self.body.records, {}, "被拒的没有派发")
        self.assertEqual(submit(key="a"), {"action_key": "a", "state": "accepted"})
        self.assertEqual(submit(key="a")["action_key"], "a", "同 key 同请求体：返回已有状态")
        self.rejected("action_key_reused", submit, key="a", cid="wave")
        self.rejected("busy", submit, key="b", cid="wave")
        self.body.latch.trip("test")
        self.rejected("stop_latched", submit, key="c", peer=object())   # 锁存排在持有者之前

    def test_not_owned_is_blocked_with_the_reason(self):
        epoch = self.acquire()
        self.go2.set_mode("passive")
        self.advance(1.5)
        r = self.rejected("not_lease_holder", self.body.submit, self.brain,
                          {"action_key": "k", "capability_id": "sit", "epoch": epoch, "args": {}})
        self.assertTrue(r)   # 接管作废了租约
        self.go2.set_mode("ai_agent")
        self.advance(1.3)
        self.go2.fault()      # 保护蹲下：身体不健康
        self.advance(0.25)
        r = self.rejected("blocked", self.submit, "sit")
        self.assertIn("protective_crouch", r.data["blockers"])


class LegErrorTests(BodyCase):
    """瞬时串口错误自动恢复，持续错误阻止动作。"""

    TIMEOUT = ['', 'SDK serial transaction timeout', '', '']

    def test_a_leg_error_seen_in_one_status_neither_blocks_nor_reaches_the_brain(self):
        self.acquire()
        self.go2.leg_errors = list(self.TIMEOUT)
        self.advance(0.2)                                   # 一次状态（5 Hz）正好撞上
        self.go2.leg_errors = ['', '', '', '']
        state = self.body.state()
        self.assertNotIn("go2_leg_error", state["blockers"] + state["issues"])
        self.submit("sit")
        self.assertEqual(self.until_end()["state"], "succeeded")

    def test_a_leg_error_that_stays_blocks_from_the_second_status(self):
        self.acquire()
        self.go2.leg_errors = list(self.TIMEOUT)
        self.advance(0.45)                                  # 连着两次状态都报
        self.assertIn("go2_leg_error", self.body.state()["blockers"])
        r = self.rejected("blocked", self.submit, "sit")
        self.assertIn("go2_leg_error", r.data["blockers"])
        self.go2.leg_errors = ['', '', '', '']
        self.advance(0.25)
        self.assertNotIn("go2_leg_error", self.body.state()["blockers"])


class ActionTests(BodyCase):
    def effect(self, record):
        (effect,) = record["result"]["effects"]
        return effect

    def test_turn_closes_on_the_imu_and_is_verified(self):
        self.submit("rotate_relative", direction="clockwise", angle_deg=90)
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        effect = self.effect(record)
        self.assertEqual((effect["effect"], effect["verdict"]), ("relative_heading_reached", "verified"))
        self.assertAlmostEqual(effect["evidence"][0]["measured"]["angle_deg"], 90, delta=5)
        self.assertAlmostEqual(math.degrees(self.telemetry.pose["yaw"]), -90, delta=5)
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))
        self.assertEqual([d["state"] for n, d in self.events if n == "action.state"], ["running"])

    def test_forward_walk_measured_by_strides_is_verified(self):
        self.submit("move_relative", direction="forward", distance_m=1.0)
        effect = self.effect(self.until_end())
        self.assertEqual((effect["verdict"], effect["evidence"][0]["source"]), ("verified", "leg_stride"))

    def test_turn_stopped_at_the_edge_of_the_tolerance_settles_despite_a_wobbling_heading(self):
        # 轻微的航向抖动不应重启已进入容差的转向。
        start = self.telemetry.pose["yaw"]
        self.submit("rotate_relative", direction="clockwise", angle_deg=180)
        turning = False
        for _ in range(400):                                   # 走到第一次出零：进了容差
            self.advance(0.05)
            yaw = self.body.output.last_velocity[3]
            if yaw:
                turning = True
            elif turning:
                break
        self.telemetry.turn_budget_rad = 0.0                   # 机身就停在这儿：短促的转向指令带不动它
        left = math.pi - abs(self.telemetry.pose["yaw"] - start)
        for i in range(140):                                   # IMU 航向读数在容差边上来回：差 3.8° / 4.3°
            if self.body.records["a1"]["terminal"]:
                break
            self.telemetry.heading_offset = math.radians(4.3 if i % 2 else 3.8) - left
            self.advance(0.25)
        record = self.body.get("a1")
        self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"), record.get("message"))
        self.assertEqual(self.effect(record)["verdict"], "verified")

    def test_turn_timeout_says_where_it_was_stuck(self):
        self.telemetry.turn_budget_rad = math.radians(120)               # 转到一半转不动了
        self.submit("rotate_relative", direction="clockwise", angle_deg=180)
        record = self.until_end()
        self.assertEqual((record["state"], record["code"]), ("failed", "timeout"))
        self.assertRegex(
            record["message"], r"^转向超时：还差 (59|60)\.\d°（容差 4\.0°），还在转，进了容差又出去重转 0 次；关节静止"
        )

    def measured(self, record):
        return self.effect(record)["evidence"][0]["measured"]["distance_m"]

    def test_forward_walk_zeroes_early_for_the_coast(self):
        # 提前输出零速，补偿纵向行走的滑行距离。
        self.telemetry.coast_m = 0.15
        self.submit("move_relative", direction="forward", distance_m=2.0)
        record = self.until_end()
        self.assertEqual((record["state"], self.effect(record)["verdict"]), ("succeeded", "verified"))
        self.assertAlmostEqual(self.measured(record), 2.0, delta=0.05)

    def test_backward_walk_zeroes_early_too(self):
        self.telemetry.coast_m = 0.17
        self.submit("move_relative", direction="backward", distance_m=1.0)
        record = self.until_end()
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertAlmostEqual(self.measured(record), 1.0, delta=0.07)

    def test_a_body_that_does_not_coast_walks_the_rest(self):
        # 提前出零后停得比预计早、差得超过容差：不提前量再补一段，不能就这样报到了
        self.submit("move_relative", direction="forward", distance_m=1.0)
        with self.assertLogs("go2_runtime.actions.motion", "INFO") as logs:
            record = self.until_end()
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertAlmostEqual(self.measured(record), 1.0, delta=0.03)
        self.assertEqual(len([m for m in logs.output if "再补一段" in m]), 1)

    def test_a_short_walk_still_moves(self):
        self.submit("move_relative", direction="forward", distance_m=0.1)
        record = self.until_end()
        self.assertEqual(record["state"], "succeeded")
        self.assertGreater(self.measured(record), 0.04)

    def test_sidestep_does_not_zero_early(self):
        self.telemetry.coast_m = 0.15                # 横移按下发速度估，量不到滑行：照旧走到头才出零
        self.submit("move_relative", direction="left", distance_m=0.5)
        record = self.until_end()
        self.assertAlmostEqual(self.measured(record), 0.5, delta=0.02)

    def test_an_imu_heading_jump_ends_a_walk(self):
        self.submit("move_relative", direction="forward", distance_m=2.0)
        self.advance(1.0)
        self.telemetry.heading_offset = 0.67  # go2's attitude reset: the walk steers by this heading
        record = self.until_end()
        self.assertEqual((record["state"], record["code"]), ("failed", "heading_feedback_lost"))

    def test_sidestep_has_only_open_loop_evidence(self):
        self.submit("move_relative", direction="left", distance_m=0.5)
        record = self.until_end()
        effect = self.effect(record)
        self.assertEqual(record["state"], "succeeded")
        self.assertEqual((effect["verdict"], effect["evidence"][0]["closed_loop"]), ("unverified", False))

    def test_default_distance_is_filled_in(self):
        self.submit("move_relative", direction="backward")
        self.assertEqual(self.body.records["a1"]["filled"], {"direction": "backward", "distance_m": 1.0})

    def test_each_posture_is_reached(self):
        for i, (cid, posture) in enumerate((("sit", "sitting"), ("stand", "standing"), ("lie_down", "lying"),
                                            ("stand", "standing"), ("wave", "standing"))):
            key = f"p{i}"
            self.submit(cid, key=key)
            record = self.until_end(key)
            self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"), (cid, record))
            effect = self.effect(record)
            self.assertEqual((effect["verdict"], effect["evidence"][0]["measured"]), ("verified", {"posture": posture}))
            self.assertEqual(self.body.state()["posture"], posture)   # 状态里报的姿势跟着变（招手做完回到站着）

    def test_turn_after_sit_enters_walk_without_a_foreign_transition(self):
        self.submit("sit", key="s")
        self.until_end("s")
        self.submit("rotate_relative", key="t", direction="counterclockwise", angle_deg=45)
        self.assertEqual(self.until_end("t")["state"], "succeeded")
        self.assertEqual(self.body.ownership.foreign_transitions, 0)

    def test_wave_waves_then_stands_back_up(self):
        """go2 的招手不会自己停，body/1 的 succeeded 又要求它启动的运动都停了：挥几秒由 runtime 自己放下站好。
        原来进了招手就报成功，狗接着挥，动作记录却结束了，取消、唤醒、失联都管不到它（审查复现）。"""
        self.submit("wave")
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        asked = [(t, mode) for t, mode, accepted, _ in self.go2.requests if accepted and mode in ("wave", "stand")]
        self.assertEqual([mode for _, mode in asked][-2:], ["wave", "stand"])
        self.assertGreaterEqual(asked[-1][0] - asked[-2][0], WAVE_HOLD_S)
        self.assertEqual(self.go2.status().mode, "stand")
        self.assertEqual(self.body.moving_sources(), [])
        self.assertEqual(self.effect(record)["evidence"][0]["measured"], {"posture": "standing"})

    def test_a_wave_that_cannot_be_put_down_is_still_moving(self):
        """站立被拒、前腿还在挥：不能报 halted，仍是运动来源；租约丢了要停止并锁存（S-2、S-8）。"""
        real = self.go2.set_mode
        self.go2.set_mode = lambda mode: ModeReply(False, "refused") if mode == "stand" else real(mode)
        self.submit("wave")
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "return_rejected", False))
        self.assertEqual(self.go2.status().mode, "wave")
        self.assertEqual(self.body.moving_sources(), ["skill"])
        self.renewing = False
        self.advance(self.config.lease_ttl_s + 0.5)
        self.assertEqual(self.stops, [("lease_expired", "lease_expired")])

    def lose_replies(self, deliver):
        """go2 节点的回复丢了：deliver 为真时请求其实送到了（照做），为假时没送到。"""
        real = self.go2.set_mode

        def lost(mode):
            if deliver:
                real(mode)
            return ModeReply(False, "set_mode_timeout", unknown=True)

        self.go2.set_mode = lost
        return real

    def test_a_lost_reply_is_not_reported_as_a_rejection(self):
        """审查复现：go2 接受了坐下但回复丢了，原来回 blocked go2_rejected、删掉记录，原 key 对不上账（E-8）。"""
        real = self.lose_replies(deliver=True)
        self.assertEqual(self.submit("sit")["state"], "accepted")
        self.go2.set_mode = real
        record = self.until_end()
        self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"))
        self.assertEqual([r["action_key"] for r in self.body.list()], ["a1"])
        self.assertEqual(self.body.ownership.foreign_transitions, 0)   # 迟到的切换是我们的，不是遥控接管

    def test_a_request_that_never_arrived_ends_as_failed(self):
        real = self.lose_replies(deliver=False)
        self.assertEqual(self.submit("sit")["state"], "accepted")
        epoch = self.body.epoch
        self.go2.set_mode = real
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "timeout", True))
        # 没送到不是遥控接管：控制权、epoch 都不动，下一个动作照常
        self.assertEqual((self.body.ownership.foreign_transitions, self.body.epoch), (0, epoch))
        self.submit("stand", key="a2")
        self.assertEqual(self.until_end("a2")["state"], "succeeded")

    def test_a_walk_whose_entry_reply_was_lost_still_walks(self):
        self.submit("sit", key="s")
        self.until_end("s")                    # 坐着：走路要先请求 ai_agent
        self.lose_replies(deliver=True)
        self.submit("move_relative", direction="forward", distance_m=0.5)
        record = self.until_end()
        self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"))

    def test_cancel_skill_asks_for_stand_and_ends_halted(self):
        self.submit("wave")
        self.advance(1.5)
        self.body.cancel(self.brain, "a1")
        record = self.body.get("a1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.assertEqual(self.go2.requests[-1][1:3], ("stand", True))

    def test_cancel_during_fixstand_before_a_skill_asks_for_stand(self):
        """FixStand 也是 stand 模式，后面排着技能：不发站立就当已停，技能照样开始（审查复现过）。"""
        for cid, mode in (("wave", "wave"), ("sit", "sit")):
            with self.subTest(cid):
                self.submit(cid, key=cid)
                self.advance(0.3)
                self.assertEqual(
                    (self.go2.status().mode, self.go2.status().reason), ("stand", "FixStand before " + mode)
                )
                self.body.cancel(self.brain, cid)
                self.assertTrue(self.body.get(cid)["halted"])
                self.assertEqual(self.go2.requests[-1][1:3], ("stand", True))
                self.advance(3.0)
                self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
                self.assertEqual((self.body.ownership.owned, self.body.ownership.foreign_transitions), (True, 0))

    def test_cancel_before_the_status_shows_the_skill_asks_for_stand(self):
        """取消时手里的快照还是请求前的站姿：看不出技能排没排上，照样发站立。"""
        self.submit("stand", key="s")
        self.until_end("s")
        self.submit("wave")
        self.assertEqual((self.go2.status().mode, self.go2.status().reason), ("stand", ""))
        self.body.cancel(self.brain, "a1")
        self.assertEqual(self.go2.requests[-1][1:3], ("stand", True))
        self.advance(3.0)
        self.assertEqual(self.go2.status().mode, "stand")

    def test_cancel_standing_still_sends_nothing(self):
        self.submit("stand")
        self.advance(1.0)
        sent = len(self.go2.requests)
        self.body.cancel(self.brain, "a1")
        self.assertTrue(self.body.get("a1")["halted"])
        self.assertEqual(len(self.go2.requests), sent)

    def test_cancel_walk_zeroes_at_once(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        self.advance(1.0)
        self.body.cancel(self.brain, "a1")
        record = self.body.get("a1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))

    def test_remote_takeover_cancels_without_latching(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        epoch = self.body.epoch
        self.advance(1.0)
        self.go2.set_mode("passive")          # 操作员用遥控放下
        self.advance(0.5)
        record = self.body.get("a1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "ownership_lost", True))
        state = self.body.state()
        self.assertNotEqual(state["epoch"], epoch)
        self.assertEqual((state["owned"], state["ownership_reason"], state["latch"]["latched"]),
                         (False, "remote_control", False))
        self.assertIsNone(self.body.holder)
        self.assertNotIn("stand", [r[1] for r in self.go2.requests[-2:]], "接管后不和操作员抢")

    def test_stuck_walk_fails_and_contradicts(self):
        self.submit("move_relative", direction="forward", distance_m=2.0)
        self.telemetry.travel_budget_m = 1.0   # 走到一半卡住
        record = self.until_end()
        self.assertEqual((record["state"], record["code"]), ("failed", "no_progress"))
        effect = self.effect(record)
        self.assertEqual(effect["verdict"], "contradicted")
        self.assertAlmostEqual(effect["evidence"][0]["measured"]["distance_m"], 1.0, delta=0.15)

    def test_open_loop_mode_reports_unverified(self):
        self.body.effects_mode = ("open_loop", 1.0)
        self.submit("sit")
        effect = self.effect(self.until_end())
        self.assertEqual(effect["verdict"], "unverified")

    def test_safe_stop_stands_up_from_walking_but_leaves_a_sitting_dog(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        self.advance(1.0)
        self.body.latch.trip("test")
        self.body.abort_all("stop")
        self.assertEqual(self.body.safe_stop(), "")
        self.assertEqual(self.go2.requests[-1][1:3], ("stand", True))
        self.assertEqual(self.body.moving_sources(), [])
        self.assertEqual(self.body.get("a1")["code"], "stop")

    def test_safe_stop_right_after_a_skill_request_asks_for_stand(self):
        """站着时刚请求了招手，手里的快照还是请求前的站姿：照样请求站立，不然锁存以后狗开始招手。"""
        self.submit("stand", key="s")
        self.until_end("s")
        self.submit("wave")
        self.body.latch.trip("test")
        self.body.abort_all("stop")
        self.assertEqual(self.body.safe_stop(), "")
        self.assertEqual(self.go2.requests[-1][1:3], ("stand", True))
        self.advance(3.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))

    def test_unlock_check(self):
        self.submit("move_relative", direction="forward", distance_m=3.0)
        self.advance(1.0)
        self.assertIn("还有运动来源在动", self.body.unlock_check())
        self.body.abort_all("stop")
        self.advance(1.0)
        self.assertEqual(self.body.unlock_check(), "")
        self.telemetry.stale = True
        self.assertIn("身体检查不过", self.body.unlock_check())


class ControlHandoverTests(BodyCase):
    RAW = {"go2_robot": "go2-demo", "ros_domain_id": 1}
    AI_GAIT = "walk"

    def fresh_snapshot_before_tick(self):
        self.clock.now += 0.25
        self.go2.advance(0.25)
        self.assertTrue(self.body.ownership.owned)

    def test_navigation_switch_prevents_stand_even_before_tick(self):
        self.go2.set_mode("navigation")
        self.fresh_snapshot_before_tick()
        self.assertTrue(self.go2.status().navigation_enabled)
        with patch.object(self.go2, "set_mode") as send:
            self.assertIn("navigation_selected", self.body.safe_stop())
            send.assert_not_called()
        self.body.tick()
        self.assertFalse(self.body.ownership.owned)

    def test_identity_mismatch_invalidates_existing_lease_and_refuses_reentry(self):
        self.acquire()
        self.go2.robot = "other"
        self.fresh_snapshot_before_tick()
        with patch.object(self.go2, "set_mode") as send:
            self.assertIn("go2_robot_mismatch", self.body.safe_stop())
            send.assert_not_called()
        self.advance(0.5)
        self.assertFalse(self.body.ownership.owned)
        self.assertIsNone(self.body.holder)

    def test_new_ai_session_cannot_inherit_lease(self):
        self.submit("wave")
        self.advance(1.6)
        self.assertTrue(self.body.active())
        epoch = self.body.epoch
        self.go2.set_mode("ai_agent")
        self.advance(0.5)
        self.assertTrue(self.body.ownership.owned)
        self.assertNotEqual(epoch, self.body.epoch)
        self.assertIsNone(self.body.holder)
        self.assertEqual(self.body.get("a1")["code"], "ownership_lost")

    def test_late_relay_between_switch_and_tick_is_zero(self):
        epoch = self.acquire()
        self.body.gate.open_for("n1", epoch)
        self.go2.set_mode("navigation")
        self.fresh_snapshot_before_tick()
        self.body.output.allow_relay("n1", self.clock.now)
        with patch.object(self.go2, "send_velocity") as send:
            self.body._relay_velocity(0.4, 0, 0, self.clock.now)
            send.assert_called_once_with("ai_agent", 0.0, 0.0, 0.0)
        self.assertFalse(self.body.output.relaying("n1", self.clock.now))


class BV2GaitTests(ActionTests):
    """AI 档支持 b_v2_stand，接管时仍检查控制权。"""
    AI_GAIT = "b_v2_stand"

    def test_the_handover_holds_and_a_walk_succeeds(self):
        self.assertEqual(self.go2.mode, self.AI_GAIT)
        self.assertTrue(self.body.ownership.owned)
        self.assertEqual(self.body.ownership.foreign_transitions, 0)
        self.submit("move_relative", direction="forward", distance_m=1.0)
        record = self.until_end()
        self.assertEqual(record["state"], "succeeded", record.get("code"))
        self.assertAlmostEqual(self.measured(record), 1.0, delta=0.1)
        self.assertEqual(self.body.ownership.foreign_transitions, 0)

    def test_a_turn_succeeds(self):
        self.submit("rotate_relative", direction="counterclockwise", angle_deg=90.0)
        self.assertEqual(self.until_end()["state"], "succeeded")


class SuperMimicGaitTests(BV2GaitTests):
    """Cover older controllers that use SuperMimic in AI mode."""

    AI_GAIT = "supermimic_rough"


class Go2SkillTests(BodyCase):
    """跳跃、直立、倒立和空翻按控制器收尾顺序模拟。"""

    HIGH = {"handstand", "leggedstand", "backflip", "forward_flip", "right_flip"}

    def caps(self):
        return {c["capability_id"]: c for c in self.body.capabilities()}

    def effect(self, record):
        (effect,) = record["result"]["effects"]
        return effect

    def asked(self):
        """go2 接受了的模式请求，按先后。"""
        return [mode for _, mode, accepted, _ in self.go2.requests if accepted]

    def until_mode(self, mode, limit=6.0):
        waited = 0.0
        while self.go2.status().mode != mode and waited < limit:
            self.advance(0.05)
            waited += 0.05
        self.assertEqual(self.go2.status().mode, mode)

    def test_descriptors_carry_risk_and_checks(self):
        self.body.arm(60)
        caps = self.caps()
        jump = caps["forward_jump"]
        self.assertEqual((jump["risk_class"], jump["resumable"], jump["expected_effects"], jump["operator_checks"]),
                         ("elevated", False, ["skill_completed"], ["前方一米半没有人和东西"]))
        self.assertNotIn("standard_id", jump)                      # 标准词表里没有跳
        self.assertEqual({c for c, d in caps.items() if d["risk_class"] == "high"}, self.HIGH)
        self.assertTrue(all(caps[c]["operator_checks"] for c in self.HIGH))
        self.assertEqual((caps["wave"]["standard_id"], caps["wave"]["risk_class"]), ("gesture.wave", "normal"))
        self.assertNotIn("operator_checks", caps["wave"])

    def test_jump_runs_and_ends_standing(self):
        self.submit("forward_jump")
        self.until_mode("forward_jump")
        self.assertEqual(self.body.moving_sources(), ["skill"])
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.asked()[-1], "forward_jump")          # 落地回站立是 go2 自己做的，我们没再发
        effect = self.effect(record)
        self.assertEqual((effect["effect"], effect["verdict"]), ("skill_completed", "verified"))
        self.assertEqual(effect["evidence"][0], {"source": "go2_status", "closed_loop": True,
                                                 "measured": {"posture": "standing"}})
        self.assertEqual(self.body.ownership.foreign_transitions, 0)
        self.submit("move_relative", key="w", direction="forward", distance_m=0.5)   # 跳完照常走
        self.assertEqual(self.until_end("w")["state"], "succeeded")

    def test_a_stand_before_the_jump_started_is_not_the_jump(self):
        """跳之前的 FixStand 也是 stand：没见到 forward_jump 之前不算做完。"""
        self.submit("forward_jump")
        self.advance(0.6)
        self.assertEqual((self.go2.status().mode, self.go2.status().reason), ("stand", "FixStand before forward_jump"))
        self.assertFalse(self.body.records["a1"]["terminal"])

    def test_cancel_during_a_jump_lets_the_go2_finish_it(self):
        self.submit("forward_jump")
        self.until_mode("forward_jump")
        self.body.cancel(self.brain, "a1")
        record = self.body.get("a1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.assertEqual(self.go2.requests[-1][1:], ("stand", True, "finishing motion before stand"))
        self.advance(5.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.body.ownership.foreign_transitions, 0)

    def test_dance_is_played_to_the_end_and_ends_standing(self):
        """跳舞 22 s（运控 1100 帧 × 20 ms），前面 FixStand、后面站稳，动作上限 40 s 里做得完。"""
        self.submit("dance")
        self.until_mode("dance")
        started = self.clock.now
        self.assertEqual(self.body.moving_sources(), ["skill"])
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        self.assertGreaterEqual(self.clock.now - started, 22.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.asked()[-1], "dance")                 # 跳完回站立是 go2 自己做的
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertEqual(self.body.ownership.foreign_transitions, 0)
        self.submit("move_relative", key="w", direction="forward", distance_m=0.5)   # 跳完照常走
        self.assertEqual(self.until_end("w")["state"], "succeeded")

    def test_cancel_during_a_dance_is_refused_and_the_dance_goes_on(self):
        """跳舞期间拒绝取消，动作自然结束。"""
        self.submit("dance")
        self.until_mode("dance")
        self.advance(3.0)
        sent = len(self.go2.requests)
        error = self.rejected("not_interruptible", self.body.cancel, self.brain, "a1")
        self.assertIn("停不下来", error.message)
        self.assertAlmostEqual(error.data["remaining_s"], 22.0, delta=0.5)      # 25 s 的上限里过了 3 s
        self.assertEqual(len(self.go2.requests), sent)               # 一条都没到 go2
        self.assertFalse(self.body.records["a1"]["terminal"])
        self.advance(10.0)
        self.assertAlmostEqual(
            self.rejected("not_interruptible", self.body.cancel, self.brain, "a1").data["remaining_s"], 12.0, delta=0.5
        )                      # 再问一次：剩得更少
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("dance", ["skill"]))
        self.rejected("busy", self.submit, "sit", key="s")           # 跳完之前别的动作起不来
        started = self.clock.now
        record = self.until_end()
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        self.assertLessEqual(self.clock.now - started, 12.0)         # 在它说的时间里做完了
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.body.ownership.foreign_transitions, 0)
        self.assertFalse(self.body.latch.latched)
        self.submit("sit", key="s2")                                 # 跳完照常用
        self.assertEqual(self.until_end("s2")["state"], "succeeded")

    def test_stop_during_a_dance_reports_the_stand_as_not_done(self):
        """停止赶上跳舞：站立照发（排上了），这一步照实记没生效，核实时技能还算在动；跳完以后安全停止照常。"""
        self.submit("dance")
        self.until_mode("dance")
        self.advance(3.0)
        self.body.abort_all("stop")                                 # 停止的第一步
        self.assertFalse(self.body.get("a1")["halted"])
        self.assertIn("做完才站立", self.body.safe_stop())
        self.assertEqual(self.go2.requests[-1][1:], ("stand", True, "finishing motion before stand"))
        self.assertEqual(self.body.moving_sources(), ["skill"])
        self.advance(22.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.body.safe_stop(), "")

    def test_cancel_before_the_dance_starts_drops_it(self):
        """还在 FixStand、没开始跳：站立顶掉排着的跳舞，算停下了。"""
        self.submit("dance")
        self.advance(0.3)
        self.assertEqual((self.go2.status().mode, self.go2.status().reason), ("stand", "FixStand before dance"))
        self.body.cancel(self.brain, "a1")
        self.assertTrue(self.body.get("a1")["halted"])
        seen = set()
        for _ in range(80):                                          # 4 s 里一次都没进过跳舞
            self.advance(0.05)
            seen.add(self.go2.status().mode)
        self.assertEqual((seen, self.body.moving_sources()), ({"stand"}, []))

    def usable(self):
        return {cid for cid, c in self.caps().items() if c["available"]} & self.HIGH

    def test_high_skills_only_while_the_operator_has_armed(self):
        """未布防时高风险能力可见但不可执行。"""
        caps = self.caps()
        self.assertEqual(self.HIGH & set(caps), self.HIGH)
        self.assertEqual({caps[c]["unavailable_reason"] for c in self.HIGH}, {NOT_ARMED})
        self.assertEqual(self.usable(), set())
        error = self.rejected("capability_not_armed", self.submit, "backflip")
        self.assertEqual(error.message, NOT_ARMED)
        self.events.clear()
        self.body.arm(30)
        self.assertEqual(self.usable(), self.HIGH)
        (pushed,) = [d for n, d in self.events if n == "capabilities.changed"]
        self.assertTrue(all(c["available"] for c in pushed["capabilities"] if c["capability_id"] in self.HIGH))
        self.assertEqual(self.body.state()["x"]["armed_s"], 30)
        self.events.clear()
        self.advance(30.5)                                          # 到点自己撤
        self.assertEqual(self.usable(), set())
        self.assertEqual(len([n for n, _ in self.events if n == "capabilities.changed"]), 1)
        self.assertEqual(self.body.state()["x"]["armed_s"], 0)
        self.rejected("capability_not_armed", self.submit, "backflip", key="b2")

    def test_a_stop_disarms(self):
        self.body.arm(600)
        self.body.abort_all("stop")                                 # 停止的第一步
        self.assertFalse(self.body.armed())
        self.body.arm(600)
        self.body.latch.trip("test")                                # 锁存着不算布防
        self.assertFalse(self.body.armed())
        self.assertEqual(self.usable(), set())

    def test_flip_lands_and_walks_itself_back_to_stand(self):
        for cid in ("backflip", "forward_flip", "right_flip"):
            with self.subTest(cid):
                self.body.arm(60)
                self.submit(cid, key=cid)
                seen = set()
                while not self.body.records[cid]["terminal"]:
                    self.advance(0.05)
                    seen.add(self.go2.status().mode)
                record = self.body.get(cid)
                self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
                self.assertLessEqual({cid, "walk", "stand"}, seen)    # 空翻、落地后走 2 s、再站好
                self.assertEqual(self.asked()[-1], cid)               # 整个收尾我们一条都没发
                self.assertEqual(self.effect(record)["verdict"], "verified")
                self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
                self.assertEqual(self.body.ownership.foreign_transitions, 0)

    def test_nothing_is_sent_while_a_flip_is_in_the_air(self):
        """空翻做到一半，go2 收到站立会立刻切过去、不等落地：取消被拒（not_interruptible）、什么都不发，动作照常做完；
        停止（锁存的那个）的安全停止也不发站立，照实报这一步没做。"""
        self.body.arm(60)
        self.submit("backflip")
        self.until_mode("backflip")
        sent = len(self.go2.requests)
        error = self.rejected("not_interruptible", self.body.cancel, self.brain, "a1")
        self.assertLessEqual(error.data["remaining_s"], 10.0)
        self.assertFalse(self.body.records["a1"]["terminal"])
        self.assertEqual(self.body.moving_sources(), ["skill"])       # 还在翻：是运动来源
        problem = self.body.safe_stop()                              # 真要停止（租约丢了）时
        self.assertIn("空中不发站立", problem)
        self.assertEqual(len(self.go2.requests), sent)               # 一条都没到 go2
        started = self.clock.now
        record = self.until_end()                                    # 它自己落地、走 2 s、站好
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        self.assertLessEqual(self.clock.now - started, error.data["remaining_s"])
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.body.ownership.foreign_transitions, 0)
        self.assertEqual(self.body.safe_stop(), "")                  # 站好以后安全停止照常（不用再动它）

    def test_cancel_before_the_flip_starts_drops_it(self):
        """还在 FixStand、空翻没开始：站立照发，排着的空翻撤掉。"""
        self.body.arm(60)
        self.submit("backflip")
        self.advance(0.3)
        self.assertEqual((self.go2.status().mode, self.go2.status().reason), ("stand", "FixStand before backflip"))
        self.body.cancel(self.brain, "a1")
        self.assertTrue(self.body.get("a1")["halted"])
        self.advance(4.0)
        self.assertEqual(self.go2.status().mode, "stand")
        self.assertNotIn("backflip", {m for _, m, _, _ in self.go2.requests[-1:]})
        self.assertEqual(self.body.moving_sources(), [])

    def test_upright_stand_is_held_then_brought_down(self):
        for cid in ("handstand", "leggedstand"):
            with self.subTest(cid):
                self.body.arm(60)
                self.submit(cid, key=cid)
                self.until_mode(cid)
                self.assertEqual(self.body.moving_sources(), ["skill"])
                record = self.until_end(cid)
                self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
                asked = [(t, m) for t, m, ok, _ in self.go2.requests if ok and m in (cid, "stand")]
                self.assertEqual([m for _, m in asked][-2:], [cid, "stand"])
                self.assertGreaterEqual(asked[-1][0] - asked[-2][0], UPRIGHT_HOLD_S)
                self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
                self.assertEqual(self.body.ownership.foreign_transitions, 0)
                self.assertEqual(self.effect(record)["verdict"], "verified")

    def test_cancel_during_an_upright_stand_brings_it_down(self):
        self.body.arm(60)
        self.submit("handstand")
        self.until_mode("handstand")
        self.advance(1.0)
        self.body.cancel(self.brain, "a1")
        self.assertTrue(self.body.get("a1")["halted"])
        self.assertEqual(self.go2.requests[-1][1:], ("stand", True, "BackStandEnd before FreeWalk"))
        self.advance(6.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assertEqual(self.body.ownership.foreign_transitions, 0)

    def test_a_skill_the_go2_refuses_is_not_started(self):
        """控制器拒绝技能后不能报告动作已开始。"""
        real = self.go2.set_mode
        self.go2.set_mode = lambda mode: ModeReply(False, "比心暂时禁用") if mode == "heart" else real(mode)
        error = self.rejected("blocked", self.submit, "heart")
        self.assertEqual(error.data["blockers"], ["go2_rejected"])
        self.assertEqual(self.body.records, {})


class SkillsOffTests(BodyCase):
    RAW = {"skills_off": {"heart": "运控暂时禁用了比心", "backflip": "这只狗背着相机，不翻"}}

    def test_a_skill_switched_off_stays_listed_with_its_reason(self):
        caps = {c["capability_id"]: c for c in self.body.capabilities()}
        self.assertEqual(
            (caps["heart"]["available"], caps["heart"]["unavailable_reason"]), (False, "运控暂时禁用了比心")
        )
        self.assertTrue(caps["forward_jump"]["available"])
        error = self.rejected("unavailable", self.submit, "heart")
        self.assertEqual(error.message, "运控暂时禁用了比心")
        self.assertEqual(self.go2.requests[-1][1], "ai_agent")       # 没有到 go2
        # 关掉的 high：布防不布防都说这只狗的原因，不说"要先布防"（布防了也做不了）
        self.assertEqual(caps["backflip"]["unavailable_reason"], "这只狗背着相机，不翻")
        self.assertEqual(caps["forward_flip"]["unavailable_reason"], NOT_ARMED)
        self.rejected("unavailable", self.submit, "backflip", key="b0")
        self.body.arm(60)
        caps = {c["capability_id"]: c for c in self.body.capabilities()}
        self.assertEqual((caps["backflip"]["available"], caps["backflip"]["unavailable_reason"]),
                         (False, "这只狗背着相机，不翻"))
        self.assertTrue(caps["forward_flip"]["available"])
        self.rejected("unavailable", self.submit, "backflip", key="b")


class LateRequestTests(BodyCase):
    """set_mode 发出去没回复（unknown），动作结束以后 go2 才处理：动作结束证明不了请求不会再执行。
    审查复现过：原来当成遥控接管——没有动作、没有运动来源、也不停止。"""

    def lag(self):
        """go2 节点卡住：set_mode 排着、回 unknown。缓过来按发出的顺序处理（unitree_go2 node.cpp：/go2/set_mode
        在一个互斥回调组里）。one() 只处理最早那个，flush() 全处理，recover() 之后新请求先等排着的处理完。"""
        real, queue = self.go2.set_mode, []

        def held(mode):
            queue.append(mode)
            return ModeReply(False, "set_mode_timeout", unknown=True)

        def flush():
            while queue:
                real(queue.pop(0))

        def in_order(mode):
            flush()
            return real(mode)

        class Lag:
            pass

        lag = Lag()
        lag.queue, lag.flush = queue, flush
        lag.one = lambda: real(queue.pop(0))
        lag.recover = lambda: setattr(self.go2, "set_mode", in_order)
        self.go2.set_mode = held
        return lag

    def cancel(self, key="a1"):
        self.advance(0.5)
        self.body.cancel(self.brain, key)
        return self.body.get(key)

    def assert_ours(self):
        self.assertEqual((self.body.ownership.owned, self.body.ownership.foreign_transitions), (True, 0))

    def arrives_late(self, cid, end):
        lag = self.lag()
        self.submit(cid)
        record = end()
        self.assertFalse(record["halted"])                       # 收尾的站立也没回复
        self.assertEqual(self.body.moving_sources(), ["unanswered_set_mode"])
        self.assertEqual(lag.queue, [self.body.runners[cid].skill.go2_mode, "stand"])
        lag.one()                                                # 卡住的请求这时才被处理
        self.advance(2.0)
        self.assertEqual(self.go2.status().mode, self.body.runners[cid].skill.go2_mode)
        self.assert_ours()
        self.assertIn("unanswered_set_mode", self.body.moving_sources())   # 收尾的站立还排着，会把它撤掉
        self.assertEqual(lag.queue, ["stand"])                   # 不再多发
        lag.flush()
        self.advance(4.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources(), lag.queue), ("stand", [], []))
        self.assert_ours()

    def test_a_lost_wave_arriving_after_cancel_is_still_ours(self):
        self.arrives_late("wave", self.cancel)

    def test_a_lost_wave_arriving_after_timeout_is_still_ours(self):
        self.arrives_late("wave", self.until_end)

    def test_a_lost_sit_arriving_after_cancel_is_still_ours(self):
        self.arrives_late("sit", self.cancel)       # 站起来时 reason 是 "sit recovery before stand"

    def test_a_lost_sit_arriving_after_timeout_is_still_ours(self):
        self.arrives_late("sit", self.until_end)

    def test_a_lost_lie_down_arriving_after_cancel_is_still_ours(self):
        self.arrives_late("lie_down", self.cancel)

    def test_a_lost_wave_still_waving_is_a_moving_skill(self):
        lag = self.lag()
        self.submit("wave")
        self.cancel()
        lag.one()
        self.advance(2.0)
        self.assertEqual(self.body.moving_sources(), ["skill", "unanswered_set_mode"])

    def test_lost_requests_of_several_actions_are_carried_out_in_order(self):
        """节点一直卡着：坐下、取消它的站立、招手、取消它的站立都没回复；缓过来一个个照做，都是我们的。"""
        lag = self.lag()
        self.submit("sit")
        self.cancel()
        self.submit("wave", key="a2")
        self.cancel("a2")
        self.assertEqual(lag.queue, ["sit", "stand", "wave", "stand"])
        while lag.queue:
            lag.one()
            self.advance(3.0)
            self.assert_ours()
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))

    def test_a_reply_to_a_later_request_settles_the_lost_one(self):
        """节点在取消前缓过来：取消发的站立排在招手后面处理，它的回复给招手定案，halted 为真。"""
        lag = self.lag()
        self.submit("wave")
        self.advance(0.5)
        lag.recover()
        self.assertTrue(self.cancel()["halted"])
        self.advance(3.0)
        self.assertEqual((self.go2.status().mode, self.body.moving_sources()), ("stand", []))
        self.assert_ours()

    def test_a_stop_while_requests_are_lost_asks_for_stand_once(self):
        """停止的站立和取消的站立是同一个请求：没回复不再叠一份。"""
        lag = self.lag()
        self.submit("wave")
        self.cancel()
        self.assertEqual(self.body.safe_stop(), "go2 没接受站立：set_mode_timeout")
        self.assertEqual(lag.queue, ["wave", "stand", "stand"])
        self.assertEqual(self.body.ownership.unanswered(), ["stand", "wave"])


class LatchTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "state" / "latch.json"

    def test_missing_or_unreadable_state_means_latched(self):
        self.assertEqual(Latch(self.path).state["reason"], "state_missing")
        self.path.parent.mkdir()
        self.path.write_text("{not json")
        self.assertEqual(Latch(self.path).state["reason"], "state_unreadable")

    def test_trip_keeps_the_first_reason_and_survives_a_restart(self):
        write_state(self.path, dict(UNLATCHED))
        latch = Latch(self.path)
        self.assertFalse(latch.latched)
        latch.trip("one")
        latch.trip("two")
        latch.persist()
        again = Latch(self.path)
        self.assertEqual((again.latched, again.state["reason"]), (True, "one"))
        again.clear()
        self.assertFalse(again.latched)
        self.assertEqual(Latch(self.path).state["reason"], "unclean_shutdown")
        again.finish()
        self.assertFalse(Latch(self.path).latched)

    def test_failed_startup_write_and_stop_during_unlock_fail_closed(self):
        write_state(self.path, dict(UNLATCHED))
        with patch("go2_runtime.safety.latch.write_state", side_effect=OSError("read only")):
            latch = Latch(self.path)
        self.assertTrue(latch.latched)

        def interrupt(path, state):
            latch.trip("concurrent_stop")
            write_state(path, state)

        with patch("go2_runtime.safety.latch.write_state", interrupt), self.assertRaises(OSError):
            latch.clear()
        self.assertTrue(latch.latched)
        self.assertTrue(Latch(self.path).latched)


if __name__ == "__main__":
    unittest.main()
