"""navigate_place 对着假导航和假 go2 跑：到点和核验、取消、停止、定位丢失、上下线、参数、租约、接管、halted、进度，
以及后端卡住、出错、交来不对的东西。

假导航按假身体的真实位姿走（它只跟着假 go2 收到的速度动），所以闸门出零时它到不了：测的是 runtime 的整条链。
前半是 body 层，时钟、假 go2 和导航后端的线程（navigation/worker.py，不起线程、一拍推一轮）一起推；后半经信封层、
按真时间跑停止、租约和退出（test_server.py 的测试模式）。
"""

import asyncio
import json
import math
import time
import unittest
from pathlib import Path

from test_body import BodyCase
from test_server import Client, ServerCase

from go2_runtime import app
from go2_runtime.actions.navigate import (
    AVAILABLE_HOLD_S,
    FACE_BACK_MAX_S,
    FACE_MIN_RAD,
    FACE_TIMEOUT_S,
    HALT_CONFIRM_S,
    PROGRESS_PERIOD_S,
    SEEK_EN_ROUTE_ROUNDS,
    SEEK_PAUSE_S,
    SEEK_TURNS,
    SEEK_UNSURE_S,
)
from go2_runtime.body import Body
from go2_runtime.config import parse
from go2_runtime.go2.fake import FakeGo2
from go2_runtime.navigation.backend import ARRIVED, LOCALIZATION_LOST, PLANNING_FAILED, STUCK, NavigationError
from go2_runtime.navigation.backend import Reading, Step
from go2_runtime.navigation.fake import STUCK_S, FakeNavigator, wrap
from go2_runtime.navigation.worker import STALE_S, BackendWorker
from go2_runtime.safety.readiness import FakeTelemetry

PLACES = [{"name": "门口", "x": 2.0, "y": 0.0}, {"name": "厨房", "x": 1.5, "y": 1.5},
          {"name": "仓库", "x": 30.0, "y": 0.0}]
NAVIGATION = {"backend": "fake", "places": PLACES}


def schema_errors(pointer, instance):
    """直接校验安装的 Omni Agent 提供的 body/1 契约，缺少契约不能算通过。"""
    import omni_agent
    from jsonschema import Draft202012Validator
    from referencing import Registry, Resource

    contracts = Path(omni_agent.__file__).resolve().parent / "contracts"
    registry = Registry().with_resources((p.as_uri(), Resource.from_contents(json.loads(p.read_text(encoding="utf-8"))))
                                         for p in contracts.rglob("*.json"))
    validator = Draft202012Validator({"$ref": f"{(contracts / 'body/schema/body.json').as_uri()}#{pointer}"},
                                     registry=registry)
    return [f"{list(e.absolute_path)}：{e.message}" for e in validator.iter_errors(instance)]


class FakeNavigatorTests(unittest.TestCase):
    """假后端自己：地名、按位姿出速度、到点、清目标、注入。"""

    def setUp(self):
        self.now = 10.0
        self.pose = dict(x=0.0, y=0.0, yaw=0.0)
        self.nav = FakeNavigator([("门口", 2.0, 0.0), ("后面", -2.0, 0.0)], lambda: dict(self.pose), lambda: self.now)

    def test_walks_toward_the_place_and_reports_arrival(self):
        self.assertEqual(self.nav.places(), ["门口", "后面"])
        self.assertIsNone(self.nav.unavailable_reason())
        self.assertEqual(self.nav.step(self.now), Step(), "没有目标：没有速度")
        self.nav.start("门口")
        step = self.nav.step(self.now)
        self.assertIsNone(step.outcome)
        self.assertGreater(step.velocity[0], 0.1)
        self.assertEqual(self.nav.distance_to("门口"), Reading(2.0, "fake_localization", True, self.now))
        self.pose.update(x=1.9)
        self.assertEqual(self.nav.step(self.now).outcome, ARRIVED)
        self.assertTrue(self.nav.moving(), "到点后规划器还持有目标（保持位置），还是运动来源")

    def test_turns_in_place_toward_a_place_behind(self):
        self.nav.start("后面")
        vx, _, wz = self.nav.step(self.now).velocity
        self.assertEqual(vx, 0.0)
        self.assertNotEqual(wz, 0.0)

    def test_cancel_clears_the_goal(self):
        self.nav.start("门口")
        self.assertTrue(self.nav.moving())
        self.nav.cancel()
        self.assertEqual((self.nav.goal, self.nav.moving(), self.nav.step(self.now)), (None, False, Step()))
        self.assertIsNotNone(self.nav.distance_to("门口"), "清了目标照样能读到地名的距离（核验用）")

    def test_slow_and_ignored_clears(self):
        self.nav.clear_delay_s = 0.5
        self.nav.start("门口")
        self.nav.cancel()
        self.assertTrue(self.nav.moving())
        self.now += 0.6
        self.assertFalse(self.nav.moving())
        self.nav.inject("cancel_ignored")
        self.nav.start("门口")
        self.nav.cancel()
        self.now += 5
        self.assertTrue(self.nav.moving())

    def test_refusals_and_faults(self):
        with self.assertRaises(NavigationError) as e:
            self.nav.start("火星")
        self.assertEqual(e.exception.code, "unknown_place")
        self.nav.start("门口")
        for fault, outcome in (("stuck", STUCK), ("planning_failed", PLANNING_FAILED)):
            self.nav.inject(fault)
            self.assertEqual(self.nav.step(self.now).outcome, outcome)
            self.nav.inject(fault, False)
        self.nav.unlocalize("定位丢了")
        self.assertEqual(self.nav.step(self.now).outcome, LOCALIZATION_LOST)
        self.assertIn("定位丢了", self.nav.unavailable_reason())
        self.assertIsNone(self.nav.distance_to("门口"))
        with self.assertRaises(NavigationError):
            self.nav.start("门口")

    def test_a_body_that_does_not_move_is_stuck(self):
        self.nav.start("门口")
        outcome = None
        while self.now < 10.0 + STUCK_S + 0.5 and outcome is None:
            outcome = self.nav.step(self.now).outcome
            self.now += 0.05
        self.assertEqual(outcome, STUCK)


class FakeLocalizedTests(unittest.TestCase):
    """假后端的 localized()（backend.py「原地找位置」）。"""

    def test_tells_only_missing_the_fix_from_cannot_tell(self):
        pose = dict(x=0.0, y=0.0, yaw=0.0)
        nav = FakeNavigator([("门口", 2.0, 0.0)], lambda: dict(pose), lambda: 10.0)
        self.assertIs(nav.localized(), True)
        nav.unlocalize()
        self.assertIsNone(nav.localized(), "说不上：原地找也没用的那种")
        nav.unlocalize("认不出位置", seekable=True)
        self.assertIs(nav.localized(), False)
        nav.relocalize_facing(math.pi / 2)
        self.assertIs(nav.localized(), False)
        pose.update(yaw=math.pi / 2 - 0.1)
        self.assertIs(nav.localized(), True, "转到那个朝向附近就认出来")
        self.assertIsNone(nav.unavailable_reason())


class NavCase(BodyCase):
    RAW = {"navigation": NAVIGATION}

    def make_navigator(self):
        return FakeNavigator([(p["name"], p["x"], p["y"]) for p in PLACES], lambda: dict(self.telemetry.pose),
                             self.clock)

    def setUp(self):
        self.cycling = True   # 假的"后端线程"在转；False 是后端卡住了
        super().setUp()
        self.events.clear()   # 起来时导航的能力出现那一条不算
        self.timed = []   # (时刻, 事件名, data)
        emit = self.body.emit
        self.body.emit = lambda name, data: (self.timed.append((self.clock.now, name, data)), emit(name, data))
        self.body.output.log = []

    def before_tick(self):
        if self.cycling:
            self.body.navigation.cycle()

    def go(self, place="门口", key="n1"):
        return self.submit("navigate_place", key=key, place=place)

    def until_phase(self, phase, key="n1", limit=10.0):
        waited = 0.0
        while self.body.records[key].get("phase") != phase and waited < limit:
            self.advance(0.05)
            waited += 0.05
        self.assertEqual(self.body.records[key].get("phase"), phase)

    def navigating(self, place="门口", seconds=1.0):
        self.go(place)
        self.until_phase("navigating")
        self.advance(seconds)

    def moved_since(self, mark):
        return [c for c in self.body.output.log[mark:] if c["moving"]]

    def effect(self, record):
        (effect,) = record["result"]["effects"]
        return effect

    def caps_events(self):
        return [{c["capability_id"]: c for c in d["capabilities"]}["navigate_place"]
                for n, d in self.events if n == "capabilities.changed"]


class NavigateTests(NavCase):
    def test_descriptor_follows_the_standard_vocabulary(self):
        cap = {c["capability_id"]: c for c in self.body.capabilities()}["navigate_place"]
        self.assertEqual((cap["standard_id"], cap["kind"], cap["expected_effects"], cap["resumable"], cap["available"]),
                         ("motion.navigate_place", "motion", ["place_reached"], True, True))
        self.assertEqual(cap["input_schema"]["properties"]["place"]["enum"], ["门口", "厨房", "仓库"])
        self.assertEqual((cap["title"], cap["risk_class"], cap["max_duration_s"]), ("去一个地方", "normal", 300.0))
        errors = schema_errors("/$defs/descriptor", cap)
        self.assertEqual(errors, [])

    def test_reaches_the_place_and_verifies_it_closed_loop(self):
        self.go("厨房")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        effect = self.effect(record)
        self.assertEqual((effect["verdict"], effect["target"], effect["tolerance"]),
                         ("verified", {"distance_to_goal_m": 0}, {"distance_to_goal_m": 0.5}))
        (evidence,) = effect["evidence"]
        self.assertTrue(evidence["closed_loop"])
        self.assertLessEqual(evidence["measured"]["distance_to_goal_m"], 0.5)
        pose = self.telemetry.pose
        self.assertLess(math.hypot(pose["x"] - 1.5, pose["y"] - 1.5), 0.5, "真的走到了（假身体的位姿）")
        # 停下以后：目标清了、闸门关了、最后一条速度是零，没有运动来源
        self.assertIsNone(self.navigator.goal)
        self.assertGreaterEqual(self.navigator.cancels, 1)
        self.assertEqual(self.body.moving_sources(), [])
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))
        self.assertIn("到了", record["message"])
        for name, pointer, data in (("action.end", "/$defs/event_data/action.end", self.ends()[-1]),
                                    ("action.get", "/$defs/action_record", record)):
            errors = schema_errors(pointer, data)
            self.assertEqual(errors, [], name)

    def test_progress_is_reported_at_most_5_hz(self):
        self.go("门口")
        self.until_end("n1")
        progress = [(t, d) for t, n, d in self.timed if n == "action.state" and "progress" in d]
        self.assertGreaterEqual(len(progress), 3)
        times = [t for t, _ in progress]
        self.assertGreaterEqual(min(b - a for a, b in zip(times, times[1:])), 0.2 - 1e-9)
        self.assertGreaterEqual(min(b - a for a, b in zip(times, times[1:])), PROGRESS_PERIOD_S - 1e-9)
        for _, d in progress:
            self.assertEqual(d["state"], "running")
            self.assertTrue(0 <= d["progress"]["fraction"] <= 1)
            self.assertIn("门口", d["progress"]["message"])
            errors = schema_errors("/$defs/event_data/action.state", d)
            self.assertEqual(errors, [])
        self.assertGreater(progress[-1][1]["progress"]["fraction"], 0.5)

    def test_cancel_clears_the_backend_goal(self):
        self.navigating()
        self.assertEqual(self.navigator.goal, "门口")
        self.body.cancel(self.brain, "n1")
        self.assertEqual(self.body.get("n1")["state"], "canceling", "清目标投递给后端的线程，等它确认")
        self.advance(0.1)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.assertIsNone(self.navigator.goal)
        self.assertFalse(self.navigator.moving())
        mark, pose = len(self.body.output.log), dict(self.telemetry.pose)
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [], "取消以后假驱动收不到运动命令")
        self.assertLess(math.hypot(self.telemetry.pose["x"] - pose["x"], self.telemetry.pose["y"] - pose["y"]), 0.05)
        self.assertEqual(self.effect(record)["verdict"], "contradicted", "半路取消：离目标还远")

    def test_a_slow_clear_reports_canceling_then_halted(self):
        self.navigator.clear_delay_s = 0.4
        self.navigating()
        self.body.cancel(self.brain, "n1")
        self.assertEqual(self.body.get("n1")["state"], "canceling")
        self.assertIn("canceling", [d["state"] for n, d in self.events if n == "action.state"])
        self.advance(0.6)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))

    def test_a_goal_that_cannot_be_cleared_is_not_halted(self):
        """后端清不掉目标：halted 照实报假（大脑会升级为停止），它仍是运动来源，租约丢了要停止并锁存（S-2、S-8）。"""
        self.navigator.inject("cancel_ignored")
        self.navigating()
        self.body.cancel(self.brain, "n1")
        self.advance(HALT_CONFIRM_S + 0.2)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", False))
        self.assertIn("navigation", self.body.moving_sources())
        self.assertIn("navigation", self.body.unlock_check())
        r = self.rejected("blocked", self.go, key="n2")  # 上一个目标还没清掉：不叠新目标
        self.assertEqual(r.data["blockers"], ["navigation_still_moving"])
        self.renewing = False
        self.advance(self.config.lease_ttl_s + 0.2)
        self.assertEqual(self.stops, [("lease_expired", "lease_expired")])

    def test_localization_lost_fails_the_action(self):
        """后端说不上定位的那种丢法（原地找也没用）：停着等一会儿，等不到就照原来的原因失败，一下都不转。"""
        self.navigating()
        self.navigator.unlocalize("定位丢了")
        self.advance(0.2)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True))
        self.assertIn("定位丢了", record["message"])
        self.assertIsNone(self.navigator.goal)
        self.assertEqual(self.moved_since(mark), [], "说不上定位：不转、不走")
        self.assertEqual(self.navigator.starts, ["门口"])
        self.assertEqual(self.effect(record)["verdict"], "unverified", "没有定位就没有闭环读数")

    def test_stuck_and_planning_failures(self):
        for fault, code in (("stuck", "no_progress"), ("planning_failed", "planning_failed")):
            with self.subTest(fault):
                key = "k-" + fault
                self.go("门口", key=key)
                self.until_phase("navigating", key)
                self.navigator.inject(fault)
                record = self.until_end(key)
                self.navigator.inject(fault, False)
                self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", code, True))
                self.assertIsNone(self.navigator.goal)
                self.advance(1.0)

    def test_a_body_held_back_fails_and_is_contradicted(self):
        """假身体走到一半走不动（effects.set deviate 的情形）：假规划器报卡住，读数离目标超过容差。"""
        self.telemetry.travel_budget_m = 1.0
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"]), ("failed", "no_progress"))
        effect = self.effect(record)
        self.assertEqual(effect["verdict"], "contradicted")
        self.assertAlmostEqual(effect["evidence"][0]["measured"]["distance_to_goal_m"], 1.0, delta=0.2)

    def test_runtime_watchdog_when_the_backend_never_says_stuck(self):
        self.navigator._stuck = lambda *_: False      # 后端只管出速度、不判卡住
        self.telemetry.travel_budget_m = 0.5
        self.go("门口")
        self.until_phase("navigating")
        self.advance(self.config.navigation.no_progress_s - 1)
        self.assertFalse(self.body.records["n1"]["terminal"])
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "no_progress", True))
        self.assertIn("没有走近", record["message"])

    def test_backend_that_breaks_fails_the_action_and_is_cleared(self):
        self.navigating()

        def broken(now):
            raise RuntimeError("规划器崩了")

        self.navigator.step = broken
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"]), ("failed", "navigation_error"))
        self.assertIn("规划器崩了", record["message"])
        self.assertIsNone(self.navigator.goal)

    def test_stale_backend_commands_are_zeroed_by_the_gate(self):
        self.navigating()
        self.navigator.step = lambda now: Step(velocity=(0.4, 0.0, 0.0), stamp=now - 1.0)
        mark = len(self.body.output.log)
        self.advance(0.5)
        self.assertEqual(self.moved_since(mark), [])
        self.assertEqual(self.body.output.last_velocity[4], "planner_command_stale")

    def test_arrival_far_from_the_place_is_not_success(self):
        self.go("门口")
        self.until_phase("navigating")
        self.navigator.step = lambda now: Step(velocity=(0.0, 0.0, 0.0), stamp=now, outcome=ARRIVED)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "off_goal", True))
        self.assertEqual(self.effect(record)["verdict"], "contradicted")

    def test_without_a_reading_success_is_unverified(self):
        self.navigator.distance_to = lambda place: None
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        effect = self.effect(record)
        self.assertEqual((effect["verdict"], effect["evidence"]),
                         ("unverified", [{"source": "navigation_report", "closed_loop": False}]))

    def test_an_open_loop_reading_is_unverified(self):
        real = self.navigator.distance_to
        self.navigator.distance_to = lambda place: Reading(real(place).distance_m, "dead_reckoning", False,
                                                           self.clock.now)
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"))
        effect = self.effect(record)
        self.assertEqual((effect["verdict"], effect["evidence"][0]["closed_loop"]), ("unverified", False))

    def test_stale_reading_is_no_reading(self):
        real = self.navigator.distance_to
        self.navigator.distance_to = lambda place: Reading(real(place).distance_m, "fake_localization", True,
                                                           self.clock.now - 5.0)
        self.go("门口")
        self.assertEqual(self.effect(self.until_end("n1"))["verdict"], "unverified")

    def test_open_loop_effects_mode_reports_unverified(self):
        self.body.effects_mode = ("open_loop", 1.0)
        self.go("门口")
        self.assertEqual(self.effect(self.until_end("n1"))["verdict"], "unverified")



class FaceTests(NavCase):
    """启用 face_on_arrival 时，到点停稳后转到标定朝向。"""

    RAW = {"navigation": {**NAVIGATION, "face_on_arrival": True}}

    def arrive_facing(self, yaw, place="门口"):
        self.navigator.mark_heading(place, yaw)
        self.go(place)
        return self.until_end("n1")

    def off(self, yaw):
        return abs(wrap(self.telemetry.pose["yaw"] - yaw))

    def inner(self, key="n1"):
        """runtime 自己的动作记录（转了多少、转到没有：不在契约的 action 记录里）。"""
        return self.body.records[key]

    def test_the_descriptor_says_so(self):
        cap = {c["capability_id"]: c for c in self.body.capabilities()}["navigate_place"]
        self.assertIn("转到标这个地名时的朝向", cap["description"])
        self.assertEqual(cap["expected_effects"], ["place_reached"], "效果还是到没到，朝向不进核验")

    def test_turns_to_the_marked_heading_after_arriving(self):
        self.navigator.mark_heading("门口", math.pi / 2)     # 从原点朝 +x 走到门口，标的朝向在左手 90°
        self.go("门口")
        self.until_phase("facing", limit=30.0)
        self.assertIsNone(self.navigator.goal, "转之前目标已经清了：转身的速度是 runtime 自己的")
        self.assertTrue(self.body.gate.open)
        self.assertGreater(self.off(math.pi / 2), 1.0, "这时还朝着走过来的方向")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertLess(self.off(math.pi / 2), 0.12, "假身体真的转过去了")
        self.assertAlmostEqual(self.inner()["face_turn_deg"], 90.0, delta=10.0)
        self.assertTrue(self.inner()["faced"])
        self.assertIn("已经转到标它时的朝向", record["message"])
        effect = self.effect(record)
        self.assertEqual((effect["effect"], effect["verdict"]), ("place_reached", "verified"))
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.moving_sources(), [])
        mark = len(self.body.output.log)
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [])
        for name, pointer, data in (("action.end", "/$defs/event_data/action.end", self.ends()[-1]),
                                    ("action.get", "/$defs/action_record", record)):
            errors = schema_errors(pointer, data)
            self.assertEqual(errors, [], name)

    def test_turns_the_short_way_round(self):
        record = self.arrive_facing(-1.2)                    # 右手边 69°：顺时针转，不绕 291°
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertLess(self.inner()["face_turn_deg"], -50.0)
        self.assertLess(self.off(-1.2), 0.12)

    def test_a_heading_behind_is_reached_too(self):
        record = self.arrive_facing(math.pi)                 # 背后 180°（标的时候面朝来的方向）
        self.assertEqual((record["state"], self.inner()["faced"]), ("succeeded", True), record["message"])
        self.assertLess(self.off(math.pi), 0.12)

    def test_a_small_difference_is_left_alone(self):
        record = self.arrive_facing(FACE_MIN_RAD * 0.6)
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertNotIn("face_turn_deg", self.inner())
        self.assertNotIn("朝向", record["message"])
        self.assertLess(abs(self.telemetry.pose["yaw"]), 0.1, "没转：还朝着走过来的方向")

    def test_without_a_heading_in_the_reading_it_just_arrives(self):
        record = self.arrive_facing(None)
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertNotIn("face_turn_deg", self.inner())
        self.assertLess(abs(self.telemetry.pose["yaw"]), 0.1)

    def test_a_turn_that_never_gets_there_still_counts_as_arrived(self):
        self.navigator.mark_heading("门口", math.pi / 2)
        self.go("门口")
        self.until_phase("facing", limit=30.0)
        self.telemetry.turn_budget_rad = 0.3                 # 转了 17° 就转不动了
        started = self.clock.now
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertGreater(self.clock.now - started, FACE_TIMEOUT_S - 1.0)
        self.assertFalse(self.inner()["faced"])
        self.assertIn("没转到标它时的朝向", record["message"])
        self.assertEqual(self.effect(record)["verdict"], "verified", "到没到照样按距离核验")
        mark = len(self.body.output.log)
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [])

    def test_cancel_while_turning_stops_the_turn(self):
        self.navigator.mark_heading("门口", math.pi)
        self.go("门口")
        self.until_phase("facing", limit=30.0)
        self.advance(1.0)
        self.assertTrue(self.moved_since(len(self.body.output.log) - 5), "正在转")
        self.body.cancel(self.brain, "n1")
        self.advance(0.3)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [])
        self.assertGreater(self.off(math.pi), 0.5, "没转完就停了")


class FacePlacesTests(NavCase):
    """face_on_arrival 为名单时，仅在指定地点调整朝向。"""

    RAW = {"navigation": {**NAVIGATION, "face_on_arrival": ["门口"]}}

    def test_only_the_listed_places_are_turned_to(self):
        cap = {c["capability_id"]: c for c in self.body.capabilities()}["navigate_place"]
        self.assertIn("到了「门口」以后原地转到标这个地名时的朝向", cap["description"])
        self.assertIn("别的地名到了不转", cap["description"])
        other = next(p for p in cap["input_schema"]["properties"]["place"]["enum"] if p != "门口")
        self.navigator.mark_heading(other, math.pi / 2)
        self.go(other)
        record = self.until_end("n1")
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertNotIn("face_turn_deg", self.body.records["n1"])
        self.navigator.mark_heading("门口", self.telemetry.pose["yaw"] + math.pi / 2)
        self.go("门口", key="n2")
        record = self.until_end("n2", limit=120.0)
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertTrue(self.body.records["n2"]["faced"])


class FaceBackTests(NavCase):
    """到点转向后失去定位，下一次出发先转回原朝向。"""

    RAW = {"navigation": {**NAVIGATION, "face_on_arrival": True}}

    def face_then_lose(self):
        self.navigator.mark_heading("门口", math.pi / 2)
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual(record["state"], "succeeded", record["message"])
        came = self.telemetry.pose["yaw"] - math.radians(self.body.records["n1"]["face_turned_deg"])
        self.navigator.unlocalize("认不出位置", seekable=True)
        self.navigator.relocalize_facing(came)             # 只有朝着来的方向才认得出
        self.advance(0.2)
        return came

    def test_the_next_trip_turns_back_first(self):
        self.face_then_lose()
        other = next(p for p in self.navigator.places() if p != "门口")
        mark = len(self.body.output.log)
        self.go(other, key="n2")
        self.until_phase("locating", key="n2", limit=30.0)
        self.advance(0.5)
        wz = [c["values"]["wz"] for c in self.body.output.log[mark:] if c["name"] == "cmd_vel_ai" and c["values"]["wz"]]
        self.assertTrue(wz and wz[0] < 0, "顺时针转回去（刚才是逆时针转过来的），不是照例逆时针找")
        record = self.until_end("n2", limit=120.0)
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertEqual(self.body.records["n2"]["seek_turns"], 1, "转回去那一下就认出来了")

    def test_too_long_ago_it_seeks_as_usual(self):
        self.face_then_lose()
        self.advance(FACE_BACK_MAX_S + 5.0)
        other = next(p for p in self.navigator.places() if p != "门口")
        mark = len(self.body.output.log)
        self.go(other, key="n2")
        self.until_phase("locating", key="n2", limit=30.0)
        self.advance(0.5)
        wz = [c["values"]["wz"] for c in self.body.output.log[mark:] if c["name"] == "cmd_vel_ai" and c["values"]["wz"]]
        self.assertTrue(wz and wz[0] > 0, "隔久了：照例逆时针每次 90° 地找")


class FaceOffTests(NavCase):
    def test_off_by_default_the_marked_heading_is_not_turned_to(self):
        self.navigator.mark_heading("门口", math.pi / 2)
        cap = {c["capability_id"]: c for c in self.body.capabilities()}["navigate_place"]
        self.assertNotIn("朝向", cap["description"])
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual(record["state"], "succeeded", record["message"])
        self.assertNotIn("face_turn_deg", self.body.records["n1"])
        self.assertLess(abs(self.telemetry.pose["yaw"]), 0.1, "和以前一样：停下时朝着走过来的方向")


class SeekTests(NavCase):
    """原地找位置（actions/navigate.py 的 Seeker）：relocalize 这个能力，和 navigate_place 开始时只差定位的情形。"""

    def lost(self, facing=None):
        self.navigator.unlocalize("认不出位置", seekable=True)
        if facing is not None:
            self.navigator.relocalize_facing(facing)
        self.advance(0.2)

    def caps(self):
        return {c["capability_id"]: c for c in self.body.capabilities()}

    def turns_and_pauses(self, mark):
        """(每次转身的方向, 两次转身之间停了多久)，按发出去的速度数。"""
        wz = [c["values"]["wz"] for c in self.body.output.log[mark:] if c["name"] == "cmd_vel_ai"]
        runs, pauses, quiet = [], [], 0
        for value in wz:
            if value != 0.0:
                if not runs or quiet:
                    runs.append(value)
                    if len(runs) > 1:
                        pauses.append(quiet * 0.05)
                quiet = 0
            else:
                quiet += 1
        return runs, pauses

    def test_descriptor_is_the_runtimes_own_capability(self):
        cap = self.caps()["relocalize"]
        self.assertNotIn("standard_id", cap)
        self.assertEqual((cap["kind"], cap["expected_effects"], cap["risk_class"], cap["available"], cap["resumable"]),
                         ("motion", ["x-localized"], "normal", True, True))
        self.assertEqual(cap["input_schema"]["properties"], {})
        errors = schema_errors("/$defs/descriptor", cap)
        self.assertEqual(errors, [])

    def test_already_localized_succeeds_without_turning(self):
        mark = len(self.body.output.log)
        self.submit("relocalize", key="r1")
        record = self.until_end("r1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True))
        self.assertIn("没有转", record["message"])
        self.assertEqual(self.effect(record)["evidence"][0]["measured"], {"localized": True, "turns": 0})
        self.assertEqual(self.moved_since(mark), [])

    def test_turns_a_quarter_at_a_time_and_stops_where_the_stack_knows_the_place(self):
        self.lost(facing=math.pi)             # 朝后才认得出：第二次转到那边
        self.submit("relocalize", key="r1")
        record = self.until_end("r1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        effect = self.effect(record)
        self.assertEqual((effect["effect"], effect["verdict"]), ("x-localized", "verified"))
        self.assertEqual(effect["evidence"][0], {"source": "navigation_localization", "closed_loop": True,
                                                 "measured": {"localized": True, "turns": 2}})
        self.assertLess(abs(self.telemetry.pose["yaw"] - math.pi), 0.4, "认出来就停在那个朝向，不接着转")
        errors = schema_errors("/$defs/result", record["result"])
        self.assertEqual(errors, [])

    def test_a_full_circle_without_a_fix_gives_up_and_says_so(self):
        self.lost()
        mark = len(self.body.output.log)
        started = self.clock.now
        self.submit("relocalize", key="r1")
        record = self.until_end("r1", limit=70.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        self.assertIn("带我走一走", record["message"])
        effect = self.effect(record)
        self.assertEqual((effect["verdict"], effect["evidence"][0]["measured"]),
                         ("contradicted", {"localized": False, "turns": SEEK_TURNS}))
        runs, pauses = self.turns_and_pauses(mark)
        self.assertEqual(len(runs), SEEK_TURNS)
        self.assertTrue(all(wz > 0 for wz in runs), "都是逆时针")
        self.assertTrue(all(p >= SEEK_PAUSE_S - 0.1 for p in pauses), pauses)
        yaw = self.telemetry.pose["yaw"]
        self.assertLess(abs(math.atan2(math.sin(yaw), math.cos(yaw))), 0.2, "转完一圈回到原来的朝向")
        self.assertLess(self.clock.now - started, 40.0)
        self.assertEqual(self.moved_since(len(self.body.output.log) - 5), [])

    def test_cannot_tell_is_unavailable(self):
        self.acquire()
        self.navigator.unlocalize("栈没在跑")          # 说不上的那种：原地找也没用
        self.advance(0.1)
        cap = self.caps()["relocalize"]
        self.assertEqual((cap["available"], cap["unavailable_reason"]), (False, "假导航：栈没在跑"))
        self.rejected("unavailable", self.submit, "relocalize", "r1")
        self.assertFalse(self.caps()["navigate_place"]["available"])

    def test_a_moment_of_cannot_tell_mid_search_is_waited_out(self):
        """后端一时说不上（位姿刚跳）：停着等，不当场结束；说得上了接着转，等的时间不算进这一次转身。"""
        self.lost(facing=math.pi)
        self.submit("relocalize", key="r1")
        self.advance(0.5)
        self.navigator.unlocalize("位姿刚跳了")
        mark = len(self.body.output.log)
        self.advance(SEEK_UNSURE_S - 0.5)
        self.assertEqual(self.body.get("r1")["state"], "running", "还在等")
        self.assertEqual(self.moved_since(mark + 2), [], "等的时候停着")
        self.lost(facing=math.pi)
        record = self.until_end("r1", limit=60.0)
        self.assertEqual((record["state"], record["code"]), ("succeeded", "completed"), record["message"])

    def test_losing_the_stack_mid_search_ends_it(self):
        self.lost()
        self.submit("relocalize", key="r1")
        self.advance(1.5)
        self.navigator.unlocalize("栈没在跑")
        record = self.until_end("r1")
        self.assertEqual(
            (record["state"], record["code"], record["halted"]), ("failed", "navigation_unavailable", True)
        )
        self.assertEqual(self.effect(record)["verdict"], "unverified")

    def test_navigate_place_stays_up_and_finds_its_position_first(self):
        """出发时没有定位，先原地搜索，恢复定位后再出发。"""
        self.lost(facing=math.pi / 2)
        self.assertTrue(self.caps()["navigate_place"]["available"], "只差定位不下线")
        self.assertEqual(self.caps_events(), [])
        self.go("门口")
        self.until_phase("locating")
        self.advance(1.0)
        self.assertEqual(self.navigator.starts, [], "定位上之前不设目标")
        record = self.until_end("n1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual(self.navigator.starts, ["门口"])
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertEqual(self.body.records["n1"]["seek_turns"], 1)

    def test_navigate_place_gives_up_after_a_full_circle(self):
        self.lost()
        self.go("门口")
        record = self.until_end("n1", limit=70.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        self.assertIn("去「门口」", record["message"])
        self.assertIn("带我走一走", record["message"])
        self.assertEqual(self.navigator.starts, [])
        self.assertEqual(self.effect(record)["verdict"], "unverified")

    def test_a_fix_lost_again_right_after_the_search_is_not_searched_twice(self):
        self.lost(facing=math.pi / 2)
        self.go("门口")
        self.until_phase("locating")
        while self.body.records["n1"]["phase"] == "locating":
            self.advance(0.05)
        self.navigator.unlocalize("认不出位置", seekable=True)   # 刚认出来又掉了
        record = self.until_end("n1", limit=20.0)
        self.assertEqual((record["state"], record["halted"]), ("failed", True), record["message"])
        self.assertEqual(self.body.records["n1"]["seek_turns"], 1, "一个动作只找一轮")

    # 途中丢失定位时先原地搜索，恢复后继续。

    def lose_en_route(self, turns=2, place="仓库"):
        """走着走着只差定位了；turns：逆时针转到第几次的朝向才认得出，None 是怎么转都认不出。"""
        if self.body.records.get("n1") is None:
            self.go(place)
        self.until_phase("navigating", limit=60.0)
        self.advance(0.5)
        self.navigator.unlocalize("认不出位置", seekable=True)
        if turns is not None:
            self.navigator.relocalize_facing(self.telemetry.pose["yaw"] + turns * math.pi / 2)

    def test_a_fix_lost_en_route_is_searched_for_and_the_route_goes_on(self):
        """曾在距目标 4.6 m 时因重新定位耗时 61 s 中断。恢复定位后应在同一动作里继续导航。"""
        self.lose_en_route(turns=2, place="门口")
        self.until_phase("locating")
        self.advance(0.3)
        self.assertIsNone(self.navigator.goal, "找位置之前先把目标清掉")
        self.assertEqual(self.navigator.starts, ["门口"])
        record = self.until_end("n1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual(self.navigator.starts, ["门口", "门口"], "认出来以后设的是同一个目标")
        self.assertEqual(self.effect(record)["verdict"], "verified")
        self.assertEqual((self.body.records["n1"]["seek_rounds"], self.body.records["n1"]["seek_turns"]), (1, 2))
        said = [d["progress"]["message"] for _, n, d in self.timed if n == "action.state" and d.get("progress")]
        self.assertTrue(any("先原地找位置" in m for m in said), said)

    def test_a_full_circle_en_route_without_a_fix_ends_as_localization_lost(self):
        self.lose_en_route(turns=None)
        mark = len(self.body.output.log)
        record = self.until_end("n1", limit=70.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        for words in ("去「仓库」", "路上定位丢了", "转了一圈", "带我走一走"):
            self.assertIn(words, record["message"])
        runs, _ = self.turns_and_pauses(mark)
        self.assertEqual(len(runs), SEEK_TURNS)
        self.assertEqual(self.navigator.starts, ["仓库"], "没认出来就不再设目标")
        self.assertIsNone(self.navigator.goal)

    def test_en_route_searches_are_capped_per_action(self):
        for _ in range(SEEK_EN_ROUTE_ROUNDS):
            self.lose_en_route(turns=1)
            self.until_phase("locating")
        self.lose_en_route(turns=1)                    # 轮数用完以后再丢：不找了
        self.advance(0.3)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        self.assertEqual(self.moved_since(mark), [], "不再转")
        self.assertEqual(len(self.navigator.starts), 1 + SEEK_EN_ROUTE_ROUNDS)
        self.assertEqual(self.body.records["n1"]["seek_rounds"], SEEK_EN_ROUTE_ROUNDS)

    def test_cannot_tell_en_route_that_turns_into_only_missing_the_fix_is_searched(self):
        """途中位姿跳变，等待后端确认丢失定位后再开始搜索。"""
        self.navigating("仓库")
        self.navigator.unlocalize("位姿跳了，对方还报着定位")
        self.until_phase("locating")
        mark = len(self.body.output.log)
        self.advance(SEEK_UNSURE_S - 2.0)
        self.assertEqual(self.moved_since(mark), [], "说不上的时候停着等")
        self.navigator.unlocalize("认不出位置", seekable=True)
        self.navigator.relocalize_facing(self.telemetry.pose["yaw"] + math.pi / 2)
        self.until_phase("navigating", limit=30.0)
        self.assertEqual(self.navigator.starts, ["仓库", "仓库"])

    def test_cancel_during_an_en_route_search_stops_everything(self):
        self.lose_en_route(turns=None)
        self.until_phase("locating")
        self.advance(1.0)
        self.assertTrue(self.moved_since(len(self.body.output.log) - 5), "正在转")
        self.body.cancel(self.brain, "n1")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        mark = len(self.body.output.log)
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [])
        self.assertEqual(self.navigator.starts, ["仓库"])

    def test_a_backend_without_localized_fails_en_route_as_before(self):
        self.body.navigation.seeks = False             # 后端没有 localized()：不支持原地找位置
        self.navigating("仓库")
        self.navigator.unlocalize("认不出位置", seekable=True)
        record = self.until_end("n1", limit=5.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True))
        self.assertNotIn("seek_rounds", self.body.records["n1"])

    def test_cancel_while_searching_stops_the_turn(self):
        self.lost()
        self.go("门口")
        self.until_phase("locating")
        self.advance(1.0)
        self.assertTrue(self.moved_since(len(self.body.output.log) - 5), "正在转")
        self.body.cancel(self.brain, "n1")
        self.advance(0.3)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True))
        self.advance(1.0)
        self.assertEqual(self.moved_since(mark), [])

    def test_takeover_ends_the_search(self):
        self.lost()
        self.submit("relocalize", key="r1")
        self.advance(1.0)
        self.go2.set_mode("passive")          # 操作员用遥控放下
        self.advance(0.5)
        record = self.body.get("r1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "ownership_lost", True))

    def test_stop_ends_the_search_and_nothing_moves_after(self):
        self.lost()
        self.submit("relocalize", key="r1")
        self.advance(1.0)
        self.assertTrue(self.moved_since(len(self.body.output.log) - 5), "正在转")
        self.body.latch.trip("test")
        self.body.gate.close("stop_latched")
        self.body.abort_all("stop")
        mark = len(self.body.output.log)
        self.advance(1.0)
        record = self.body.get("r1")
        self.assertEqual((record["state"], record["code"]), ("canceled", "stop"))
        self.assertEqual(self.moved_since(mark), [])


class BackendTroubleTests(NavCase):
    """后端出毛病：卡住、没响应、交来不对的东西、到点后又动起来、一直没有读数、起来时留着目标。"""

    def test_no_readings_at_all_is_no_progress(self):
        """一直读不到到目标的距离：看不出有没有走近，no_progress_s 后失败，不一直走到 max_duration_s。"""
        self.navigator.distance_to = lambda place: None
        self.go("仓库")
        self.until_phase("navigating")
        self.advance(self.config.navigation.no_progress_s - 1)
        self.assertFalse(self.body.records["n1"]["terminal"])
        record = self.until_end("n1", limit=5)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "no_progress", True))
        self.assertIn("没有到目标的读数", record["message"])

    def test_arrived_but_not_cleared_is_not_a_success(self):
        """到点了，后端一直清不掉目标：不能报 succeeded（契约要 halted），按 cancel_timeout 失败。"""
        self.go("门口")
        self.until_phase("arriving")
        self.navigator.inject("cancel_ignored")
        self.navigator.start("门口")          # 清不掉：目标一直在
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "cancel_timeout", False))

    def test_moving_again_while_finishing_a_success_is_not_a_success(self):
        """到点、确认清了、停稳了，收尾时后端又动起来（清目标反倒又出速度）：不能报 succeeded 加 halted 为假，
        改报 failed / cancel_timeout（审查第 4 条）。"""
        self.go("门口")
        self.until_phase("arriving")
        real, calls = self.navigator.cancel, []

        def cancel():
            real()
            calls.append(1)
            if len(calls) == 2:                # 到点清一次，结束（succeeded）再清一次：这一次后端又动起来
                self.navigator.moving = lambda: True

        self.navigator.cancel = cancel
        record = self.until_end("n1")
        self.assertEqual(len(calls), 2)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "cancel_timeout", False))
        self.assertIn("没确认停下", record["message"])

    def test_a_wrong_step_is_a_navigation_error(self):
        """适配器交来类型不对的东西：不抛到节拍里，动作按 navigation_error 结束、目标清掉。"""
        for i, bad in enumerate((Step(velocity=(0.3, 0.0, 0.0), stamp="现在"), Step(velocity=(0.3, 0.0)),
                                 Step(velocity=(0.3, "快", 0.0)), "前进")):
            with self.subTest(bad=bad):
                key = f"bad{i}"
                self.go("仓库", key=key)
                self.until_phase("navigating", key)
                self.navigator.step = lambda now, bad=bad: bad
                record = self.until_end(key)
                del self.navigator.step
                self.assertEqual(
                    (record["state"], record["code"], record["halted"]), ("failed", "navigation_error", True)
                )
                self.assertIn("不对", record["message"])
                self.assertIsNone(self.navigator.goal)
                self.advance(1.0)

    def test_a_wrong_reading_is_no_reading(self):
        real = self.navigator.distance_to
        self.navigator.distance_to = lambda place: Reading("一米", "x", True, self.clock.now)
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual(record["state"], "succeeded")
        self.assertEqual(self.effect(record)["verdict"], "unverified")
        self.navigator.distance_to = real

    def test_a_hung_backend_does_not_hold_up_the_tick(self):
        """后端卡住（线程不转）：节拍照常、在走的导航失败、按在动算，能力下线；接管、租约照常检测。"""
        self.navigating()
        self.cycling = False
        self.advance(STALE_S + HALT_CONFIRM_S + 0.4)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]),
                         ("failed", "navigation_unresponsive", False))
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))
        self.assertIn("navigation", self.body.moving_sources())
        cap = {c["capability_id"]: c for c in self.body.capabilities()}["navigate_place"]
        self.assertEqual((cap["available"], cap["unavailable_reason"]), (False, "导航模块 0.5 s 没有响应"))
        self.renewing = False
        self.advance(self.config.lease_ttl_s + 0.2)
        self.assertEqual(self.stops, [("lease_expired", "lease_expired")], "后端卡住时租约照样过期、要求停止")

    def test_leftover_goal_is_cleared_at_startup(self):
        nav = FakeNavigator([("门口", 2.0, 0.0)], lambda: dict(self.telemetry.pose), self.clock)
        nav.start("门口")                     # 上次留下的目标
        config = parse({"socket": str(self.dir / "b2.sock"), "state_dir": str(self.dir / "state"),
                        "navigation": {"backend": "fake", "places": [{"name": "门口", "x": 2.0, "y": 0.0}]}})
        body = Body(config, self.go2, self.telemetry, navigator=nav, navigation_threaded=False, clock=self.clock)
        body.navigation.cycle()
        self.assertIsNone(nav.goal)
        self.assertEqual(body.moving_sources(), [])


class WorkerTests(unittest.TestCase):
    """后端的线程（navigation/worker.py）真起线程：后端拿着锁卡住时，读快照、投递都不阻塞。"""

    def test_a_backend_hung_inside_cancel_blocks_nobody(self):
        pose = dict(x=0.0, y=0.0, yaw=0.0)
        nav = FakeNavigator([("门口", 2.0, 0.0)], lambda: dict(pose))
        worker = BackendWorker(nav)
        self.addCleanup(worker.close)
        self.addCleanup(nav.close)
        token = worker.start("门口")
        deadline = time.monotonic() + 2
        while worker.start_result(token) is None and time.monotonic() < deadline:
            time.sleep(0.01)
        nav.inject("cancel_hangs")
        clear = worker.clear()
        time.sleep(STALE_S + 0.2)
        t0 = time.monotonic()
        for _ in range(100):
            worker.sample()
            worker.moving()
            worker.confirmed(clear)
            worker.clear()
        self.assertLess(time.monotonic() - t0, 0.05, "读快照、投递不等后端")
        self.assertTrue(worker.moving(), "没响应按在动算")
        self.assertFalse(worker.confirmed(clear))
        nav.inject("cancel_hangs", False)
        deadline = time.monotonic() + 2
        while not worker.confirmed(clear) and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(worker.confirmed(clear))
        self.assertIsNone(nav.goal)


class TimeoutTests(NavCase):
    RAW = {"navigation": {**NAVIGATION, "max_duration_s": 10}}

    def test_timeout(self):
        self.go("仓库")
        record = self.until_end("n1", limit=15)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "timeout", True))
        self.assertIn("超过 10 s 还没到", record["message"])
        self.assertIsNone(self.navigator.goal)


class AvailabilityTests(NavCase):
    def test_unlocalized_goes_offline_and_comes_back(self):
        """未定位：能力下线、带原因、推 capabilities.changed，提交回 unavailable；
        定位恢复后连续能用一会儿才上线（BC-10）。"""
        self.acquire()
        self.navigator.unlocalize()
        self.advance(0.1)
        (offline,) = self.caps_events()
        self.assertEqual(offline["available"], False)
        self.assertIn("还没定位", offline["unavailable_reason"])
        r = self.rejected("unavailable", self.go)
        self.assertIn("还没定位", r.message)
        self.assertEqual((self.body.records, self.navigator.starts), ({}, []))
        self.navigator.relocalize()
        self.advance(AVAILABLE_HOLD_S / 2)
        self.assertEqual(len(self.caps_events()), 1, "刚恢复还不上线：定位来回跳时不刷能力表")
        self.rejected("unavailable", self.go)
        self.advance(AVAILABLE_HOLD_S)
        events = self.caps_events()
        self.assertEqual([e["available"] for e in events], [False, True])
        self.assertNotIn("unavailable_reason", events[-1])
        self.assertEqual(self.go()["state"], "accepted")
        for event in events:
            errors = schema_errors("/$defs/descriptor", event)
            self.assertEqual(errors, [])

    def test_flapping_localization_does_not_flood_capabilities_changed(self):
        for _ in range(10):
            self.navigator.unlocalize()
            self.advance(0.2)
            self.navigator.relocalize()
            self.advance(0.2)
        self.assertEqual([e["available"] for e in self.caps_events()], [False])

    def test_place_not_in_the_enum_is_invalid_args(self):
        self.acquire()
        for args in ({"place": "火星"}, {}, {"place": "门口", "speed": 1}, {"place": 3}):
            with self.subTest(args):
                self.rejected("invalid_args", self.body.submit, self.brain, {
                    "action_key": "k", "capability_id": "navigate_place", "epoch": self.body.epoch, "args": args})
        self.assertEqual((self.body.records, self.navigator.starts), ({}, []))

    def test_a_place_dropped_by_the_backend_is_invalid_args_after_the_next_snapshot(self):
        self.navigator._places.pop("厨房")
        self.advance(0.1)
        cap = self.caps_events()[-1]
        self.assertEqual(cap["input_schema"]["properties"]["place"]["enum"], ["门口", "仓库"],
                         "地名表变了：推新的描述符")
        self.rejected("invalid_args", self.go, "厨房")

    def test_a_place_dropped_before_the_snapshot_fails_at_start(self):
        """地名表在快照之间变了：提交照旧的表接下，后端设目标时拒绝，动作按它的原因失败。"""
        self.navigator._places.pop("厨房")
        self.assertEqual(self.go("厨房")["state"], "accepted")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "unknown_place", True))
        self.assertIn("厨房", record["message"])

    def test_not_offered_without_navigation_config(self):
        config = parse({"socket": str(self.dir / "b.sock"), "state_dir": str(self.dir / "state")})
        body = Body(config, FakeGo2(now=0.0), FakeTelemetry(localized=False), clock=lambda: 0.0)
        self.assertNotIn("navigate_place", {c["capability_id"] for c in body.capabilities()})
        self.assertEqual(body.sources(), ["velocity", "skill"])
        self.assertIsNone(body.state()["x"]["navigation"])


class InterruptionTests(NavCase):
    def test_tilt_protection_is_not_reported_as_remote_takeover(self):
        self.navigating()
        self.go2.fault("walking tilt exceeded |roll| 40 deg or |pitch| 60 deg")
        self.advance(0.5)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "ownership_lost", True))
        self.assertIn("机身倾斜过大", record["message"])
        self.assertNotIn("遥控", record["message"])
        self.assertIsNone(self.navigator.goal)

    def test_switching_to_stand_does_not_invent_a_remote_or_tilt(self):
        self.navigating()
        self.go2.set_mode("stand")
        self.advance(0.5)
        record = self.body.get("n1")
        self.assertIn("失去导航控制权", record["message"])
        self.assertNotIn("遥控", record["message"])
        self.assertNotIn("倾斜", record["message"])

    def test_lease_expiry_while_navigating_asks_for_a_stop(self):
        self.navigating()
        self.renewing = False
        self.advance(self.config.lease_ttl_s + 0.2)
        self.assertEqual(self.stops, [("lease_expired", "lease_expired")])
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))

    def test_takeover_cancels_clears_and_does_not_latch(self):
        self.navigating()
        epoch = self.body.epoch
        self.go2.set_mode("passive")          # 操作员用遥控放下
        self.advance(0.5)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "ownership_lost", True))
        self.assertIn("休眠或制动请求", record["message"])
        self.assertIsNone(self.navigator.goal)
        state = self.body.state()
        self.assertNotEqual(state["epoch"], epoch)
        self.assertEqual((state["owned"], state["latch"]["latched"]), (False, False))
        self.assertEqual(self.stops, [])

    def test_takeover_clears_a_leftover_goal(self):
        """旧边车的缺口：没有动作时规划器还留着目标，遥控切档后狗走向它。接管时不管有没有动作都清掉。"""
        self.navigator.start("门口")
        self.advance(0.1)
        self.assertIn("navigation", self.body.moving_sources())
        self.go2.set_mode("passive")
        self.advance(0.5)
        self.assertIsNone(self.navigator.goal)
        self.assertEqual(self.body.moving_sources(), [])

    def test_stop_steps_clear_the_goal_and_verify(self):
        """停止要用的几步（server.py 按 S-3 调）：取消动作、停导航来源、核实。"""
        self.navigating()
        self.body.latch.trip("test")
        self.body.gate.close("stop_latched")
        self.body.abort_all("stop")
        token = self.body.stop_navigation()
        self.advance(0.1)
        self.assertTrue(self.body.navigation.confirmed(token))
        self.assertEqual(self.body.safe_stop(), "")
        self.assertEqual(self.body.moving_sources(), [])
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "stop", True))
        self.assertIsNone(self.navigator.goal)


class NavServerTest(ServerCase):
    """经信封层、按真时间：停止、租约过期、停导航卡住、假节点一直发（测试模式，test_server.py）。"""

    async def navigate(self, place="门口"):
        epoch = (await self.brain.cmd("lease.acquire"))["data"]["epoch"]
        r = await self.brain.cmd("action.submit", {"action_key": "n", "capability_id": "navigate_place",
                                                   "epoch": epoch, "args": {"place": place}})
        self.assertTrue(r["ok"], r)
        running = await self.brain.wait_event(lambda e: e.get("name") == "action.state"
                                              and e["data"].get("progress") is not None)
        self.assertIsNotNone(running, "走起来了（有进度）")
        return epoch

    async def start_nav(self, lease_ttl_s=10):
        """租约默认放长：测试的客户端不续租，只有测租约过期的用例用 2 s。"""
        await self.start(navigation={"backend": "fake", "places": [{"name": "门口", "x": 3.0, "y": 0.0},
                                                                   {"name": "近处", "x": 0.8, "y": 0.0}]},
                         lease_ttl_s=lease_ttl_s)
        self.nav = self.body.navigator
        self.assertIn("navigate_place", {c["capability_id"] for c in self.brain.hello["data"]["capabilities"]})

    def moved_since(self, mark):
        return [c for c in self.body.output.log[mark:] if c["moving"]]

    async def test_reaches_the_place_in_real_time_verified(self):
        """测试模式（一致性用例 BC-7 跑的就是它）：按真时间走到，效果是带闭环读数的 verified。"""
        await self.start_nav()
        await self.navigate("近处")
        end = (await self.brain.wait_event(lambda e: e.get("name") == "action.end", timeout=15))["data"]
        self.assertEqual((end["state"], end["code"], end["halted"]), ("succeeded", "completed", True), end["message"])
        (effect,) = end["result"]["effects"]
        self.assertEqual((effect["verdict"], effect["evidence"][0]["source"]), ("verified", "fake_localization"))
        self.assertIsNone(self.nav.goal)

    async def test_location_tells_how_far_each_place_is_without_coordinates(self):
        """位置查询返回距各地点的当前距离，不含坐标。"""
        await self.start_nav()
        observer = await Client.open(self.raw["socket"])     # 不要租约：观察者也能问
        self.addCleanup(observer.close)
        r = await observer.cmd("location.get")
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["data"], {"known": True, "places": [{"place": "近处", "distance_m": 0.8},
                                                               {"place": "门口", "distance_m": 3.0}]}, "近的在前")
        await self.navigate("近处")
        await self.brain.wait_event(lambda e: e.get("name") == "action.end", timeout=15)
        near = {p["place"]: p["distance_m"] for p in (await self.brain.cmd("location.get"))["data"]["places"]}
        self.assertLess(near["近处"], 0.3, "走过去以后再问，是现在的距离")
        self.assertLess(near["门口"], 2.6)

    async def test_location_is_unknown_with_the_backends_reason(self):
        await self.start_nav()
        self.nav.localization = "还没定位上"
        r = await self.brain.cmd("location.get")
        self.assertEqual(r["data"], {"known": False, "reason": "假导航：还没定位上", "places": []})

    async def test_location_without_navigation_is_unsupported(self):
        await self.start()
        r = await self.brain.cmd("location.get")
        self.assertEqual((r["ok"], r["code"]), (False, "unsupported"), r)

    async def test_stop_while_navigating(self):
        await self.start_nav()
        await self.navigate()
        stopper = await Client.open(self.raw["socket"])
        self.addCleanup(stopper.close)
        receipt = (await stopper.cmd("stop", {"reason": "test"}))["data"]
        self.assertEqual({k: receipt[k] for k in ("latched", "stopped", "failures")},
                         {"latched": True, "stopped": True, "failures": []})
        end = await self.brain.wait_event(lambda e: e.get("name") == "action.end")
        self.assertEqual((end["data"]["state"], end["data"]["code"], end["data"]["halted"]), ("canceled", "stop", True))
        self.assertIsNone(self.nav.goal)
        self.assertEqual(self.body.moving_sources(), [])

    async def test_lease_expiry_while_navigating_stops_and_latches(self):
        await self.start_nav(lease_ttl_s=2)
        self.tick_before_abort()
        await self.navigate()                 # 大脑卡死：连接还在，不续租
        end = await self.brain.wait_event(lambda e: e.get("name") == "action.end", timeout=5)
        self.assertEqual((end["data"]["state"], end["data"]["code"], end["data"]["halted"]),
                         ("canceled", "lease_expired", True))
        self.assertTrue(self.body.latch.latched)
        self.assertEqual(self.body.latch.state["reason"], "lease_expired")
        self.assertIsNone(self.nav.goal)
        self.assertEqual(self.body.moving_sources(), [])

    async def test_hung_navigation_stop_still_gets_a_receipt(self):
        """清目标的调用拿着后端自己的锁卡住（SC-13 的情形，最糟的适配器）：回执在各步时限之和（2.2 s）内发出，
        stopped=false、failures 记下；事件循环、节拍都不卡：卡着的时候 status 照常回，遥控接管照常检测。"""
        await self.start_nav()
        await self.navigate()
        self.nav.inject("cancel_hangs")
        self.addCleanup(self.nav.inject, "cancel_hangs", False)
        t0 = time.monotonic()
        receipt = (await self.brain.cmd("stop", {"reason": "test"}))["data"]
        self.assertLess(time.monotonic() - t0, 2.2)
        self.assertEqual((receipt["latched"], receipt["stopped"]), (True, False))
        self.assertTrue(any("navigation" in f for f in receipt["failures"]), receipt["failures"])
        self.assertTrue(self.body.latch.latched)
        observer = await Client.open(self.raw["socket"])
        self.addCleanup(observer.close)
        t0 = time.monotonic()
        state = (await observer.cmd("status"))["data"]
        self.assertLess(time.monotonic() - t0, 0.5)
        self.assertTrue(state["x"]["navigation"]["moving"], "后端没响应：按在动算")
        self.assertIn("navigation", await self.loop_call(self.body.unlock_check), "还在动：解锁被拒")
        self.body.link.fake.set_mode("passive")   # 遥控抢回：节拍照常检测
        deadline = time.monotonic() + 2
        while self.body.ownership.owned and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        self.assertFalse(self.body.ownership.owned)
        self.nav.inject("cancel_hangs", False)    # 后端缓过来：目标清掉
        await asyncio.sleep(0.5)
        self.assertIsNone(self.nav.goal)
        self.assertNotIn("navigation", self.body.moving_sources())

    async def loop_call(self, fn):
        return await asyncio.get_running_loop().run_in_executor(None, fn)

    async def test_node_publishing_while_the_gate_is_closed_never_reaches_the_dog(self):
        """SC-11 加上动作：导航在走、租约刚过期、闸门已关但停止还没取消动作的窗口里，假节点以 100 Hz 发速度；
        节拍照样把它交给闸门，假驱动收不到会动的命令。"""
        await self.start_nav()
        await self.navigate()
        stops = []
        self.body.request_stop = lambda reason, code: stops.append(reason)   # 停止先别来：留住这个窗口
        with self.body.lease_lock:
            self.body.lease_until = 0.0
        deadline = time.monotonic() + 1
        while not stops and time.monotonic() < deadline:
            await asyncio.sleep(0.01)
        self.assertEqual(stops, ["lease_expired"])
        self.assertFalse(self.body.gate.open)
        self.assertEqual(self.body.active()[0]["phase"], "navigating", "动作还在走：节拍还在转发后端的速度")
        mark = len(self.body.output.log)
        self.nav.publish(100, 3.0)
        deadline = time.monotonic() + 3.0      # 按节拍数等，不按墙钟：开发机上 sleep 有时被拉长到 0.2 s
        while len(self.body.output.log) - mark < 6 and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        sent = self.body.output.log[mark:]
        self.assertEqual(self.body.active()[0]["phase"], "navigating")
        self.assertGreaterEqual(len(sent), 6, "节拍在把假节点的速度交给闸门")
        self.assertEqual([c for c in sent if c["moving"]], [])
        await self.server.stop("lease_expired", "lease_expired")

    async def test_shutdown_closes_the_gate_before_clearing_the_goal(self):
        """退出：先关闸，再停节拍、清导航的目标，最后再出零；中间不会有一条会动的速度（审查复现过 4 条）。"""
        await self.start_nav()
        await self.navigate()
        real = self.nav.cancel

        def slow_cancel():                     # 清目标慢、拿着后端的锁：后端的线程卡住，快照里还是走的速度
            with self.nav._lock:
                time.sleep(0.4)
            real()

        self.nav.cancel = slow_cancel
        mark = len(self.body.output.log)
        await app.shutdown(self.body, self.server, clear_s=1.0)
        sent = self.body.output.log[mark:]
        self.assertEqual([c for c in sent if c["moving"]], [])
        self.assertEqual(sent[-1]["values"], {"vx": 0.0, "vy": 0.0, "wz": 0.0})
        self.assertIsNone(self.nav.goal)
        self.assertTrue(self.body.latch.latched, "有动作在执行时退出：锁存")

    async def test_test_port_lists_navigation_and_node_publish(self):
        await self.start_nav()
        tester = await Client.open(f"{self.dir}/test.sock")
        self.addCleanup(tester.close)
        self.assertIn("node.publish", tester.hello["data"]["supports"])
        self.assertEqual((await tester.cmd("sources.list"))["data"]["sources"], ["velocity", "skill", "navigation"])
        self.assertTrue((await tester.cmd("node.publish", {"rate_hz": 100, "duration_s": 0.2}))["ok"])
        self.assertEqual((await tester.cmd("node.publish", {"rate_hz": 0}))["code"], "bad_request")



if __name__ == "__main__":
    unittest.main()
