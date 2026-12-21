"""pct 后端（navigation/pct.py）：PCT 导航栈的适配器。

前半直接喂消息测适配器：地名表、能不能用、标地名、发目标、认出对方收下了、别处的目标、到点、取消用原地目标顶掉、
还在不在动。后半是 body 层：一个模拟的导航栈（收目标、出状态和速度、按 map→odom 报位姿）接在适配器上，假 go2
只跟着闸门放出去的速度动，所以测的是 runtime 的整条链。对方栈的行为是读代码推的（pct.py 的说明），没在狗上量过。
"""

import json
import math
import tempfile
import threading
import unittest
from pathlib import Path

from test_body import BodyCase

from go2_runtime.cli import format_places
from go2_runtime.navigation.backend import ARRIVED, LOCALIZATION_LOST, PLANNING_FAILED, NavigationError
from go2_runtime.navigation.pct import (ARRIVE_STILL_S, BODY_MAX_AGE_S, BODY_STALL_S, GOAL_ACK_S, GOAL_SENDS,
                                            JUMP_RECOVER_S, MARK_WINDOW_S, RELOCALIZE_GRACE_S, RESTART_GAP_S,
                                            RETRUST_STEADY_S, VELOCITY_LINGER_S,
                                            PctNavigator, Place, PlaceTable, rotate, yaw_of, VELOCITY_AHEAD_S,
                                            VELOCITY_MAX_AGE_S)
from go2_runtime.navigation.worker import BackendWorker
from go2_runtime.server import Server

MAP = "demo_office_map"
YAW90 = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))   # map 系相对 odom 转 90°
SHIFT = (1.0, -2.0, 0.0)                                            # 再平移：p_map = R·p_odom + t
STALE = "STALE: timestamp_ns=5 generation=3"                        # 对方重新定位期间的定位状态


def to_map(x, y):
    rx, ry, _ = rotate(YAW90, (x, y, 0.0))
    return rx + SHIFT[0], ry + SHIFT[1]


def to_odom(x, y):
    dx, dy = x - SHIFT[0], y - SHIFT[1]
    return dy, -dx            # 转回 -90°


def q_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class Clock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class PlaceTableTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "go2" / "places.json"

    def test_round_trip_keeps_the_order(self):
        table = PlaceTable(self.path, MAP)
        self.assertEqual(table.load(), {})
        self.assertIsNone(table.problem, "没标过不是问题")
        table.save({"门口": Place("门口", 1.0, 2.0, 0.5), "厨房": Place("厨房", -1.0, 0.0, 0.0)})
        self.assertEqual(list(PlaceTable(self.path, MAP).load()), ["门口", "厨房"])
        self.assertEqual(oct(self.path.stat().st_mode & 0o777), "0o644")
        self.assertEqual([p.name for p in self.path.parent.iterdir()], ["places.json"], "临时文件没留下")

    def test_another_map_takes_every_place_offline(self):
        PlaceTable(self.path, "old_map").save({"门口": Place("门口", 1.0, 2.0, 0.0)})
        table = PlaceTable(self.path, MAP)
        self.assertEqual(table.load(), {})
        self.assertIn("地图换了", table.problem)

    def test_a_broken_file_is_a_problem_not_a_crash(self):
        self.path.parent.mkdir(parents=True)
        self.path.write_text('{"map": "%s", "places": [{"name": "门口", "x": "nan?"}]}' % MAP, encoding="utf-8")
        table = PlaceTable(self.path, MAP)
        self.assertEqual(table.load(), {})
        self.assertIn("坏了", table.problem)

    def test_reloads_when_the_file_changes(self):
        table = PlaceTable(self.path, MAP)
        table.save({"门口": Place("门口", 1.0, 2.0, 0.0)})
        self.assertEqual(list(table.load()), ["门口"])
        PlaceTable(self.path, MAP).save({"门口": Place("门口", 1.0, 2.0, 0.0), "厨房": Place("厨房", 0.0, 0.0, 0.0)})
        self.assertEqual(list(table.load()), ["门口", "厨房"])


class AdapterCase(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.table = PlaceTable(Path(tmp.name) / "places.json", MAP)
        self.goals = []
        self.clock = Clock()
        self.nav = PctNavigator(self.table, lambda *goal: self.goals.append(goal), self.clock)
        self.rid = 7
        self.last_body = None
        self.shift = SHIFT            # 对方现在的 map→odom 平移；重新定位以后换

    def feed(self, *, body=(0.0, 0.0), yaw=0.0, localized="LOCALIZED score=0.91", status=None, jump=False):
        """喂一拍。body 变了是瞬移过去：同一时刻拆成小步喂，免得被当成 VIO 跳了（JUMP_M）；测跳变的传 jump=True。"""
        now = self.clock.now
        last = self.last_body
        if last is not None and not jump:
            n = int(math.dist(last, body) / 0.2)
            for i in range(1, n + 1):
                self.nav.on_body((last[0] + (body[0] - last[0]) * i / (n + 1),
                                  last[1] + (body[1] - last[1]) * i / (n + 1), 0.4), q_yaw(yaw), now)
        self.last_body = tuple(body)
        self.nav.on_body((body[0], body[1], 0.4), q_yaw(yaw), now)
        if localized is not None:
            self.nav.on_localization(localized, now)
        self.nav.on_alignment(self.shift, YAW90, now)
        if status is not None:
            self.nav.on_route_status(json.dumps({"state": status, "detail": "", "request_id": self.rid}), now)

    def tick(self, seconds, **feed):
        end = self.clock.now + seconds
        while self.clock.now < end - 1e-9:
            self.clock.now += 0.05
            self.feed(**feed)

    def ack(self, state):
        self.rid += 1
        self.nav.on_route_status(json.dumps({"state": state, "detail": "", "request_id": self.rid}), self.clock.now)

    def with_places(self, **places):
        self.table.save({n: Place(n, x, y, 0.0) for n, (x, y) in places.items()})


class AvailabilityTests(AdapterCase):
    def test_reasons_in_order(self):
        self.assertIn("还没有标过地名", self.nav.unavailable_reason())
        self.with_places(门口=to_map(2.0, 0.0))
        self.assertIn("导航栈没在跑", self.nav.unavailable_reason())
        self.feed(localized="UNLOCALIZED waiting")
        reason = self.nav.unavailable_reason()
        self.assertIn("UNLOCALIZED", reason)
        self.assertIn("带我走一走", reason, "慢脑拿到这句就知道请人遥控带它走")
        self.feed()
        self.assertIsNone(self.nav.unavailable_reason())
        self.clock.now += 3.0
        self.nav.on_body((0.0, 0.0, 0.4), q_yaw(0.0), self.clock.now)
        self.assertIn("还没定位上", self.nav.unavailable_reason(), "定位状态不新鲜就当没定位")
        self.clock.now += BODY_MAX_AGE_S + 0.1
        self.assertIn("导航栈没在跑", self.nav.unavailable_reason())

    def test_localized_tells_only_missing_the_fix_from_cannot_tell(self):
        """backend.py「原地找位置」：True 定位着；False 只差定位；None 说不上（栈没在跑、位姿不可信）。"""
        self.assertIsNone(self.nav.localized(), "还没收到机身位姿")
        self.feed()
        self.assertIs(self.nav.localized(), True)
        self.feed(localized=STALE)
        self.assertIs(self.nav.localized(), False)
        self.feed(localized="UNLOCALIZED")
        self.assertIs(self.nav.localized(), False)
        self.feed(body=(40.0, 0.0), jump=True)
        self.assertIsNone(self.nav.localized(), "位姿刚跳了：说不上")
        self.clock.now += BODY_MAX_AGE_S + 0.1
        self.assertIsNone(self.nav.localized(), "栈没在跑")

    def test_distance_goes_through_map_to_odom(self):
        self.with_places(门口=to_map(2.0, 0.0))
        self.feed(body=(0.5, 0.0))
        reading = self.nav.distance_to("门口")
        self.assertAlmostEqual(reading.distance_m, 1.5, places=6)
        self.assertEqual((reading.source, reading.closed_loop), ("relocalization", True))
        self.feed(body=(0.5, 0.0), localized="STALE")
        self.assertEqual(self.nav.distance_to("门口").source, "vio_odometry", "丢了定位：对方留着最后一个变换")
        self.assertIsNone(self.nav.distance_to("厨房"))

    def test_the_reading_carries_the_turn_to_the_marked_heading(self):
        """到点后的朝向（actions/navigate.py）：读数带着"现在的朝向到标这个地名时的朝向"差多少，逆时针为正。"""
        self.with_places(门口=to_map(2.0, 0.0))
        self.feed(body=(0.5, 0.0))
        here = self.nav.list_places()["here"]["yaw_deg"]
        marked = {p["name"]: p["yaw_deg"] for p in self.nav.list_places()["places"]}["门口"]
        reading = self.nav.distance_to("门口")
        want = math.radians(marked - here)
        self.assertAlmostEqual(
            math.atan2(math.sin(reading.yaw_error_rad - want), math.cos(reading.yaw_error_rad - want)), 0.0, places=2
        )
        self.assertLessEqual(abs(reading.yaw_error_rad), math.pi)


class MarkTests(AdapterCase):
    def test_marks_the_averaged_map_pose(self):
        self.tick(MARK_WINDOW_S, body=(2.0, 0.0), yaw=0.3)
        place = self.nav.mark_place(" 门口 ")
        x, y = to_map(2.0, 0.0)
        self.assertEqual((place["name"], place["x"], place["y"]), ("门口", round(x, 3), round(y, 3)))
        self.assertAlmostEqual(place["yaw_deg"], math.degrees(0.3 + math.pi / 2), places=1)
        self.assertIsNone(place["replaced"])
        self.assertEqual(self.nav.places(), ["门口"])
        self.tick(MARK_WINDOW_S + 0.2, body=(3.0, 0.0))     # 挪过去停稳，窗口里只剩新位置
        self.assertIsNotNone(self.nav.mark_place("门口")["replaced"], "同名再标是改位置")
        self.assertEqual(self.nav.forget_place("门口"), {"name": "门口"})
        self.assertEqual(self.nav.places(), [])

    def test_list_shows_localization_and_distances(self):
        self.tick(MARK_WINDOW_S, body=(2.0, 0.0))
        self.nav.mark_place("门口")
        self.tick(MARK_WINDOW_S + 0.2, body=(0.0, 0.0))
        self.nav.mark_place("访客休息区座位")
        state = self.nav.list_places()
        self.assertTrue(state["localization"]["localized"])
        self.assertEqual(
            [(p["name"], p["distance_m"]) for p in state["places"]], [("门口", 2.0), ("访客休息区座位", 0.0)]
        )
        text = format_places(state)
        self.assertIn("已定位", text)
        self.assertIn("未收到全局路线状态", text)
        self.assertIn("门口：", text)
        self.assertIn("离这里 2.00 m", text)
        self.feed(localized="UNLOCALIZED")
        self.assertIn("定位不可用", format_places(self.nav.list_places()))
        self.assertIn("不可信", format_places(self.nav.list_places()))

    def test_place_list_reports_stale_odometry_despite_localization_heartbeat(self):
        self.feed(status="idle")
        self.clock.now += BODY_MAX_AGE_S + 0.1
        self.nav.on_localization("LOCALIZED: timestamp_ns=17 generation=1", self.clock.now)
        state = self.nav.list_places()
        self.assertIsNone(state["here"])
        text = format_places(state)
        self.assertIn("机身里程计", text)
        self.assertIn("路线回执 idle", text)

    def test_refuses_without_localization_or_while_moving(self):
        self.tick(MARK_WINDOW_S, localized="UNLOCALIZED")
        with self.assertRaises(NavigationError) as e:
            self.nav.mark_place("门口")
        self.assertEqual(e.exception.code, "not_localized")
        for i in range(int(MARK_WINDOW_S / 0.05)):
            self.clock.now += 0.05
            self.feed(body=(0.01 * i, 0.0))       # 2 s 走了 0.4 m
        with self.assertRaises(NavigationError) as e:
            self.nav.mark_place("门口")
        self.assertEqual(e.exception.code, "not_still")
        with self.assertRaises(NavigationError) as e:
            self.nav.mark_place("特" * 21)
        self.assertEqual(e.exception.code, "invalid_name")

    def test_needs_enough_samples(self):
        self.feed()
        with self.assertRaises(NavigationError) as e:
            self.nav.mark_place("门口")
        self.assertEqual(e.exception.code, "too_few_samples")


class GoalTests(AdapterCase):
    def setUp(self):
        super().setUp()
        self.with_places(门口=to_map(2.0, 0.0))
        self.feed(status="idle")

    def started(self):
        self.nav.start("门口")
        self.assertEqual(self.goals[-1][0], "map")
        self.assertAlmostEqual(self.goals[-1][1], to_map(2.0, 0.0)[0])
        self.assertAlmostEqual(self.goals[-1][2], to_map(2.0, 0.0)[1])

    def test_start_refuses_what_the_stack_would_drop(self):
        with self.assertRaises(NavigationError) as e:
            self.nav.start("厨房")
        self.assertEqual(e.exception.code, "unknown_place")
        self.feed(localized="UNLOCALIZED")
        with self.assertRaises(NavigationError) as e:
            self.nav.start("门口")
        self.assertEqual(e.exception.code, "navigation_unavailable")
        self.assertEqual(self.goals, [], "对方会只打日志丢掉的目标不发")

    def test_forwards_the_controller_only_after_the_stack_took_our_goal(self):
        self.started()
        self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
        self.assertEqual(self.nav.step(self.clock.now).velocity, None, "对方还没收下：不交速度")
        self.ack("planning")
        self.clock.now += 0.05
        self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
        step = self.nav.step(self.clock.now)
        self.assertEqual((step.velocity, step.stamp, step.outcome), ((0.3, 0.0, 0.1), self.clock.now, None))
        self.clock.now += 0.5
        self.assertIsNone(self.nav.step(self.clock.now).velocity, "控制器的速度旧了不交")
        # completed 是同一请求的状态变化，不产生新的编号。
        self.nav.on_route_status(json.dumps({"state": "completed", "detail": "", "request_id": self.rid}),
                                 self.clock.now)
        self.assertEqual(self.nav.step(self.clock.now).outcome, ARRIVED)

    def test_a_short_gap_in_the_body_pose_pauses_the_route_and_a_long_one_ends_it(self):
        """位姿短时中断暂停速度转发，长时中断结束路线。"""
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        self.clock.now += BODY_MAX_AGE_S + 0.5
        self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
        step = self.nav.step(self.clock.now)
        self.assertEqual((step.velocity, step.outcome), ((0.0, 0.0, 0.0), None), "位姿断了一下：先不交速度，不结束")
        self.assertIsNone(self.nav.unavailable_reason(), "在走的路线不因为短断下线")
        self.assertIsNone(self.nav.distance_to("门口"), "读数要新鲜的位姿")
        self.tick(0.2)
        self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
        self.assertEqual(self.nav.step(self.clock.now).velocity, (0.3, 0.0, 0.1), "位姿回来了接着走")
        self.clock.now += BODY_STALL_S + 0.1
        self.assertIn("导航栈没在跑", self.nav.unavailable_reason(), "断够 BODY_STALL_S 才当栈没了")

    def test_starting_still_wants_a_fresh_body_pose(self):
        self.clock.now += BODY_MAX_AGE_S + 0.1
        with self.assertRaises(NavigationError) as e:
            self.nav.start("门口")
        self.assertEqual(e.exception.code, "navigation_unavailable")
        self.assertIn("导航栈没在跑", self.nav.unavailable_reason(), "没有目标时还是按 BODY_MAX_AGE_S 判")

    def test_a_goal_from_elsewhere_ends_ours(self):
        self.started()
        self.ack("global")
        self.ack("planning")       # RViz 里点了一个
        step = self.nav.step(self.clock.now)
        self.assertEqual(step.outcome, "foreign_goal")
        self.assertIn("别处", step.message)

    def test_a_goal_the_stack_never_took_is_sent_again_then_fails(self):
        # 定位状态与 map→odom 不匹配时，路线节点可能暂时拒绝目标。
        self.started()
        for sent in range(2, GOAL_SENDS + 1):
            self.tick(GOAL_ACK_S + 0.1)
            with self.assertLogs("go2_runtime.navigation.pct", "WARNING") as logs:
                self.assertIsNone(self.nav.step(self.clock.now).outcome)
            self.assertEqual([g[0] for g in self.goals], ["map"] * sent, "没收就再发一次")
            self.assertEqual(self.goals[-1], self.goals[0], "发的是同一个目标")
            self.assertIn("再发一次", logs.output[0])
            self.assertIn("定位状态 LOCALIZED", logs.output[0])
            self.assertIsNone(self.nav.step(self.clock.now).outcome, "刚发的还在等")
        self.tick(GOAL_ACK_S + 0.1)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            step = self.nav.step(self.clock.now)
        self.assertEqual(step.outcome, "goal_rejected")
        self.assertIn(f"发了 {GOAL_SENDS} 次", step.message)
        self.assertEqual(len(self.goals), GOAL_SENDS, "不再发")

    def test_a_goal_taken_on_the_second_send_goes_on(self):
        self.started()
        self.tick(GOAL_ACK_S + 0.1)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            self.nav.step(self.clock.now)
        self.ack("planning")
        self.assertIsNone(self.nav.step(self.clock.now).outcome)
        self.tick(GOAL_ACK_S + 0.5)
        self.assertIsNone(self.nav.step(self.clock.now).outcome, "收下以后不再发、也不算被拒")
        self.assertEqual(len(self.goals), 2)

    def test_unacknowledged_cancel_does_not_claim_a_late_goal(self):
        self.started()
        self.nav.cancel()
        self.assertTrue(self.nav.moving())
        with self.assertRaises(NavigationError):
            self.nav.start("门口")
        self.ack("global")
        self.tick(GOAL_ACK_S + 0.1)
        self.assertTrue(self.nav.moving())
        self.nav.cancel()
        self.assertEqual(len(self.goals), 1)

    def test_activation_without_new_id_does_not_trigger_a_resend(self):
        self.started()
        self.feed(status="global")
        self.tick(GOAL_ACK_S + 0.1)
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")
        self.nav.cancel()
        self.assertEqual(len(self.goals), 1)

    def test_duplicate_ack_after_retry_cannot_be_distinguished_from_takeover(self):
        # 重发的那次也被收下时编号连加两次，PCT 没有发布方标识，不能冒险跟随
        self.started()
        self.tick(GOAL_ACK_S + 0.1)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            self.nav.step(self.clock.now)
        self.ack("planning")
        self.assertIsNone(self.nav.step(self.clock.now).outcome)
        self.ack("planning")
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")
        self.nav.cancel()
        self.assertEqual([g[0] for g in self.goals], ["map", "map"])

    def test_a_goal_from_elsewhere_after_a_resend_still_ends_ours(self):
        self.started()
        self.tick(GOAL_ACK_S + 0.1)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            self.nav.step(self.clock.now)
        self.ack("planning")
        self.assertIsNone(self.nav.step(self.clock.now).outcome)
        self.tick(GOAL_ACK_S + 0.1, status=None)
        self.ack("planning")       # 重发的那次早该到了：这一个是 RViz 里点的
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")

    def test_a_goal_the_stack_has_not_taken_is_sent_again_while_it_relocalizes(self):
        """栈重新定位时未接收目标，按确认时限重发。"""
        self.started()
        self.tick(GOAL_ACK_S + 0.1, localized=STALE)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            step = self.nav.step(self.clock.now)
        self.assertIsNone(step.outcome)
        self.assertEqual(len(self.goals), 2)

    def relocalize(self, seconds):
        """在走的路线上对方重新定位 seconds：每拍照 runtime 那样问能不能用、走一步，回最后一步。"""
        step = None
        end = self.clock.now + seconds
        while self.clock.now < end - 1e-9:
            self.clock.now += 0.05
            self.feed(localized=STALE)
            self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
            reason, step = self.nav.unavailable_reason(), self.nav.step(self.clock.now)
            if step.outcome is not None:
                break
            self.assertIsNone(reason, "在走的路线不因为对方重新定位下线")
            self.assertEqual(step.velocity, (0.3, 0.0, 0.1), "控制器的速度照样交")
        return step

    def test_a_route_goes_on_while_the_stack_relocalizes(self):
        """短时重新定位期间保留路线。"""
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING") as logs:
            self.assertIsNone(self.relocalize(RELOCALIZE_GRACE_S - 0.5).outcome)
            self.assertEqual(self.nav.distance_to("门口").source, "vio_odometry", "这期间的读数记着来源")
            self.tick(0.1)
            self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
            self.assertEqual(self.nav.step(self.clock.now).velocity, (0.3, 0.0, 0.1))
        text = "\n".join(logs.output)
        self.assertEqual((text.count("导航在重新定位"), text.count("定位回来了")), (1, 1), "起止各记一条")
        self.assertIn("定位状态 STALE", text)
        self.assertEqual(self.nav.distance_to("门口").source, "relocalization")

    def test_relocalizing_past_the_grace_ends_the_route_as_localization_lost(self):
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            self.assertIsNone(self.relocalize(RELOCALIZE_GRACE_S - 0.5).outcome)
            step = self.relocalize(1.0)
        self.assertEqual(step.outcome, LOCALIZATION_LOST)
        self.assertIn("带我走一走", step.message)
        self.assertIn("还没定位上（STALE）", self.nav.unavailable_reason(), "过了时限照旧下线")

    def test_each_relocalization_gets_its_own_grace(self):
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING"):
            for _ in range(3):
                self.assertIsNone(self.relocalize(RELOCALIZE_GRACE_S * 0.6).outcome)
                self.tick(0.1)
                self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
                self.assertIsNone(self.nav.step(self.clock.now).outcome)
        self.assertEqual(self.nav.relocalized, 3)

    def test_without_a_route_losing_localization_takes_it_offline_at_once(self):
        """接着走只给在走的路线：没有目标时定位掉了马上下线，出发照旧要 LOCALIZED。"""
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        self.nav.cancel()
        self.feed(localized=STALE)
        self.assertIn("还没定位上（STALE）", self.nav.unavailable_reason())
        with self.assertRaises(NavigationError) as e:
            self.nav.start("门口")
        self.assertEqual(e.exception.code, "navigation_unavailable")

    def test_a_route_the_planner_could_not_find_ends_as_planning_failed(self):
        """规划器找不到路线时以 planning_failed 结束。"""
        self.started()
        self.ack("planning")
        self.tick(0.1, status=None)
        self.nav.on_route_status(json.dumps({"state": "failed", "detail": "PCT unavailable: no path",
                                             "request_id": self.rid}), self.clock.now)
        step = self.nav.step(self.clock.now)
        self.assertEqual(step.outcome, PLANNING_FAILED)
        self.assertIn("no path", step.message)

    def test_the_log_tells_whether_the_two_stamps_pair(self):
        self.nav.on_localization("LOCALIZED: timestamp_ns=6141928806 generation=3", self.clock.now)
        self.nav.on_alignment(SHIFT, YAW90, self.clock.now, 5000000000)
        self.started()
        self.clock.now += GOAL_ACK_S + 0.1
        self.nav.on_body((0.0, 0.0, 0.4), q_yaw(0.0), self.clock.now)
        self.nav.on_localization("LOCALIZED: timestamp_ns=6141928806 generation=3", self.clock.now)
        self.nav.on_alignment(SHIFT, YAW90, self.clock.now, 5000000000)   # 锁存的重放：不算新的
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING") as logs:
            self.nav.step(self.clock.now)
        self.assertIn("源时刻 6141928806，0.00 s 前收到", logs.output[0])
        self.assertIn(f"map→odom 源时刻 5000000000，{GOAL_ACK_S + 0.1:.2f} s 前换的", logs.output[0])
        self.assertIn("两个时刻不一样", logs.output[0])

    def test_a_velocity_that_arrived_after_this_beats_now_is_still_handed_over(self):
        self.started()
        self.ack("global")
        self.tick(0.1)
        # 回调可能在后端线程取 now 后才发布新速度。
        self.nav.on_velocity(0.75, 0.0, 0.1, self.clock.now + 0.004)
        step = self.nav.step(self.clock.now)
        self.assertEqual(step.velocity, (0.75, 0.0, 0.1))
        self.assertAlmostEqual(step.stamp, self.clock.now + 0.004)

    def test_a_velocity_stamped_far_ahead_or_too_old_is_not_handed_over(self):
        self.started()
        self.ack("global")
        self.tick(0.1)
        self.nav.on_velocity(0.75, 0.0, 0.0, self.clock.now + VELOCITY_AHEAD_S + 0.05)
        self.assertIsNone(self.nav.step(self.clock.now).velocity, "时刻晚太多是时钟不对")
        self.nav.on_velocity(0.75, 0.0, 0.0, self.clock.now - VELOCITY_MAX_AGE_S - 0.05)
        self.assertIsNone(self.nav.step(self.clock.now).velocity, "太旧的不交")

    def relayed(self):
        got = []
        self.nav.relay_to(lambda vx, vy, wz, at: got.append((vx, vy, wz)))
        return got

    def test_relay_waits_for_ack_and_stops_before_tick_on_takeover(self):
        got = self.relayed()
        self.started()
        self.nav.on_velocity(0.5, 0.0, 0.0, self.clock.now)
        self.ack("global")
        self.assertIsNone(self.nav.step(self.clock.now).velocity)
        self.nav.on_velocity(0.4, 0.0, 0.0, self.clock.now)
        self.ack("global")
        self.nav.on_velocity(0.7, 0.0, 0.0, self.clock.now)
        self.rid -= 1
        self.feed(status="global")  # 迟到的旧状态不能恢复控制权
        self.nav.on_velocity(0.8, 0.0, 0.0, self.clock.now)
        self.assertEqual(got, [(0.4, 0.0, 0.0)])
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")

    def test_second_publisher_blocks_start_and_cancels_our_route(self):
        self.nav._exclusive = lambda: False
        with self.assertRaises(NavigationError):
            self.nav.start("门口")
        self.assertEqual(self.goals, [])
        self.nav._exclusive = lambda: True
        self.started()
        self.ack("local")
        self.nav._exclusive = lambda: False
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")
        self.nav.cancel()
        self.assertEqual(len(self.goals), 1)

    def test_request_id_reset_stops_relay_without_overwriting_the_route(self):
        self.started()
        self.ack("global")
        self.rid = 0
        self.feed(status="idle")
        self.assertEqual(self.nav.step(self.clock.now).outcome, "foreign_goal")
        self.nav.cancel()
        self.assertEqual(len(self.goals), 1)

    def test_each_controller_command_is_handed_to_the_sink_at_once_while_we_hold_a_goal(self):
        got = self.relayed()
        self.nav.on_velocity(0.5, 0.0, 0.0, self.clock.now)
        self.assertEqual(got, [], "没有目标：不交")
        self.started()
        self.ack("global")
        self.tick(0.1)
        for i in range(5):                     # 控制器 100 Hz：一拍（0.05 s）里来 5 条，一条不落、不等这一拍
            self.nav.on_velocity(0.70 + 0.01 * i, 0.0, 0.1, self.clock.now + 0.01 * i)
        self.assertEqual([round(v[0], 2) for v in got], [0.70, 0.71, 0.72, 0.73, 0.74])
        self.assertTrue(self.nav.step(self.clock.now + 0.04).relay, "这一拍告诉 runtime：在直通，你不用再发")
        self.nav.cancel()
        self.nav.on_velocity(0.75, 0.0, 0.0, self.clock.now + 0.05)
        self.assertEqual(len(got), 5, "清了目标：控制器照样在发，不再交")

    def test_a_pose_that_cannot_be_trusted_hands_over_zero(self):
        got = self.relayed()
        self.started()
        self.ack("global")
        self.tick(0.1)
        self.nav.on_velocity(0.75, 0.0, 0.3, self.clock.now)
        self.clock.now += 0.05
        self.feed(body=(7.0, 0.0), jump=True)     # VIO 跳了：控制器跟着跳了的位姿出的速度不能给狗
        self.nav.on_velocity(0.75, 0.0, 0.3, self.clock.now)
        self.assertEqual(got, [(0.75, 0.0, 0.3), (0.0, 0.0, 0.0)], "不等后端线程下一轮：这一条就交零")
        step = self.nav.step(self.clock.now)
        self.assertEqual((step.velocity, step.relay), ((0.0, 0.0, 0.0), False), "这一拍是停：runtime 自己出零、撤许可")

    def test_withholding_the_controller_is_logged_once_at_each_end(self):
        """暂停和恢复转发控制器速度时分别记录一次。"""
        got = self.relayed()
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        self.nav.on_velocity(0.75, 0.0, 0.1, self.clock.now)
        self.nav.step(self.clock.now)
        with self.assertLogs("go2_runtime.navigation.pct", level="WARNING") as logs:
            self.clock.now += BODY_MAX_AGE_S + 0.2          # 位姿断了：这期间控制器照常 100 Hz 给速度
            for _ in range(30):
                self.clock.now += 0.01
                self.nav.on_velocity(0.75, 0.0, 0.1, self.clock.now)
            self.nav.step(self.clock.now)
            self.feed()                                     # 位姿回来了
            self.clock.now += 0.01
            self.nav.on_velocity(0.75, 0.0, 0.1, self.clock.now)
        self.assertEqual(got[-31:], [(0.0, 0.0, 0.0)] * 30 + [(0.75, 0.0, 0.1)])
        self.assertEqual(len(logs.output), 2, logs.output)   # 开始、结束各一条，中间 30 条零不刷屏
        self.assertRegex(logs.output[0], r"不转导航的速度、出零：机身位姿 1\.2\d s 没来（超过 1 s 不转）（第 1 回）$")
        self.assertRegex(logs.output[1], r"又照常转导航的速度了：停转了 0\.3\d s（机身位姿 1\.2\d s 没来.*第 1 回）$")
        self.assertEqual(self.nav.withheld, 1)

    def test_a_controller_that_goes_quiet_is_logged_but_a_fresh_goal_is_not(self):
        self.started()
        self.ack("global")
        self.tick(0.2, status=None)
        with self.assertNoLogs("go2_runtime.navigation.pct", level="WARNING"):
            self.assertIsNone(self.nav.step(self.clock.now).velocity)     # 刚发目标、还没听到控制器：不算
            self.nav.on_velocity(0.5, 0.0, 0.0, self.clock.now)
            self.nav.step(self.clock.now)
        with self.assertLogs("go2_runtime.navigation.pct", level="WARNING") as logs:
            self.tick(0.5, status=None)                                   # 位姿照常来，控制器 0.5 s 没出声
            self.assertIsNone(self.nav.step(self.clock.now).velocity)
            self.nav.cancel()                                             # 动作结束：这一回也收尾
        self.assertRegex(logs.output[0], r"不转导航的速度、出零：控制器的速度 0\.5\d s 没来（超过 0\.3 s 不转）")
        self.assertRegex(logs.output[1], r"又照常转导航的速度了：停转了 0\.0\d s")

    def test_a_sink_that_raises_does_not_take_the_callback_down(self):
        self.nav.relay_to(lambda *a: 1 / 0)
        self.started()
        self.ack("global")
        self.tick(0.1)
        with self.assertLogs("go2_runtime.navigation.pct", level="ERROR"):
            self.nav.on_velocity(0.5, 0.0, 0.0, self.clock.now)
        self.assertEqual(self.nav.relay_errors, 1)
        self.assertEqual(self.nav.step(self.clock.now).velocity, (0.5, 0.0, 0.0), "这一拍的速度照常经 step() 交")

    def test_without_a_sink_the_step_is_not_marked_as_relayed(self):
        self.started()
        self.ack("global")
        self.tick(0.1)
        self.nav.on_velocity(0.5, 0.0, 0.0, self.clock.now)
        self.assertFalse(self.nav.step(self.clock.now).relay)

    def test_local_fallback_arrives_by_localization(self):
        self.started()
        self.ack("local")          # PCT 规划不出来，降级成局部避障：没有 completed
        self.tick(ARRIVE_STILL_S / 2, body=(1.9, 0.0))
        self.nav.on_velocity(0.0, 0.0, 0.0, self.clock.now)
        self.assertIsNone(self.nav.step(self.clock.now).outcome)
        self.tick(ARRIVE_STILL_S + 0.05, body=(1.9, 0.0))
        self.nav.on_velocity(0.0, 0.0, 0.0, self.clock.now)
        self.assertEqual(self.nav.step(self.clock.now).outcome, ARRIVED)

    def walk(self, xs, velocity):
        """每拍挪到 xs 的下一个位置、喂控制器速度、问一次 step：返回报到点时的 x，没报是 None。"""
        for x in xs:
            self.clock.now += 0.05
            self.feed(body=(x, 0.0))
            self.nav.on_velocity(*velocity, self.clock.now)
            if self.nav.step(self.clock.now).outcome == ARRIVED:
                return x
        return None

    def test_a_global_route_that_never_reports_completed_arrives_by_localization(self):
        self.started()
        self.ack("global")         # 控制器先停在终点前，路线仍在执行。
        self.assertIsNone(self.walk([1.0 + 0.02 * i for i in range(45)], (0.4, 0.0, 0.0)), "走过来的路上不算到")
        self.assertEqual(self.walk([1.88] * 30, (0.0, 0.0, 0.0)), 1.88)

    def test_stopping_short_of_the_stacks_own_tolerance_still_arrives(self):
        self.started()
        self.ack("global")         # 已在容差内，控制器仍间歇输出速度。
        self.assertIsNone(self.walk([1.0 + 0.02 * i for i in range(36)], (0.4, 0.0, 0.0)), "走过来的路上不算到")
        self.assertEqual(self.walk([1.7] * 30, (0.12, 0.0, 0.0)), 1.7)

    def test_standing_half_a_metre_away_is_not_arriving(self):
        self.started()
        self.ack("global")
        self.assertIsNone(self.walk([1.5] * 40, (0.0, 0.0, 0.0)), "离目标 0.5 m 停住是卡住，不是到了")

    def test_arriving_takes_the_still_time_and_passing_through_does_not_count(self):
        self.started()
        self.ack("global")
        n = int(ARRIVE_STILL_S / 0.05)
        self.assertIsNone(self.walk([1.6 + 0.02 * i for i in range(40)], (0.4, 0.0, 0.0)),
                          "0.4 m/s 穿过目标点：控制器在推、机身在挪，不算到")
        self.assertIsNone(self.walk([2.0] * (n - 1), (0.0, 0.0, 0.0)), f"停住不到 {ARRIVE_STILL_S:g} s 不算")

    def test_a_controller_still_pushing_does_not_hide_a_dog_standing_still(self):
        self.started()
        self.ack("global")
        self.walk([1.0 + 0.02 * i for i in range(45)], (0.4, 0.0, 0.0))
        self.assertEqual(self.walk([1.88] * 40, (0.134, 0.0, 0.0)), 1.88,
                         "控制器一直出 0.134 m/s、机身没挪：也算停住了")

    def test_completed_still_wins_when_it_comes(self):
        self.started()
        self.ack("global")
        self.feed(body=(1.5, 0.0), status="completed")
        self.assertEqual(self.nav.step(self.clock.now).outcome, ARRIVED, "对方报了 completed 就用它，不等定位")


class CancelTests(AdapterCase):
    def setUp(self):
        super().setUp()
        self.with_places(门口=to_map(2.0, 0.0))
        self.feed(status="idle")

    def test_cancel_overrides_the_goal_with_one_where_the_dog_stands(self):
        self.nav.start("门口")
        self.ack("global")
        self.tick(0.5, body=(0.8, 0.1), yaw=0.2)
        self.nav.cancel()
        frame, x, y, yaw = self.goals[-1]
        self.assertEqual(frame, "odom", "原地目标不要定位")
        self.assertEqual((round(x, 6), round(y, 6), round(yaw, 6)), (0.8, 0.1, 0.2))
        self.assertTrue(self.nav.moving(), "对方还没收下原地目标：旧目标可能还在")
        self.ack("local")
        self.assertFalse(self.nav.moving())
        self.assertTrue(self.nav.listening(self.clock.now), "清完再听一会儿控制器")
        self.nav.on_velocity(0.134, 0.0, 0.0, self.clock.now)
        self.assertFalse(
            self.nav.moving(), "原地目标是对方的当前目标：控制器还在出速度也算清了"
        )
        self.ack("global")          # 别处又发了一个目标
        self.assertTrue(self.nav.moving(), "别处的目标照样拦")
        self.clock.now += VELOCITY_LINGER_S + 0.1
        self.assertFalse(self.nav.listening(self.clock.now))

    def test_same_cell_hold_replaces_previous_route_even_when_search_fails(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.assertEqual(self.goals[-1][0], "odom")
        self.assertTrue(self.nav.moving())
        # The saved-map planner clears the path before searching the replacement.
        # Same-cell holds can end in failed, including as the first retained reply.
        self.ack("failed")
        self.assertFalse(self.nav.moving())
        state = self.nav.list_places()
        self.assertEqual(state["route"], {"state": "failed", "request_id": self.rid, "hold": True})
        self.assertIn(f"原地目标回执 failed，request_id={self.rid}", format_places(state))
        self.nav.start("门口")
        self.ack("failed")
        self.assertFalse(self.nav.list_places()["route"]["hold"])
        self.assertEqual(self.nav.step(self.clock.now).outcome, PLANNING_FAILED)

    def test_cancel_after_the_hold_took_sends_nothing_more(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.ack("local")
        self.assertFalse(self.nav.moving())    # worker 每拍问一次：认出对方收下了原地目标
        self.nav.cancel()
        self.assertEqual(len(self.goals), 2, "已经顶掉了：再取消不再发")

    def test_a_second_cancel_before_the_stack_took_the_hold_sends_nothing_more(self):
        """原地目标确认前再次取消，不重复发送目标。"""
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.nav.cancel()
        self.assertEqual([g[0] for g in self.goals], ["map", "odom"], "原地目标发了、对方还没收：再清不再发")
        self.assertTrue(self.nav.moving(), "对方还没收下")
        self.ack("global")
        self.assertFalse(self.nav.moving(), "对方手里是我们的原地目标：清了")
        self.clock.now += GOAL_ACK_S + 0.1
        self.feed()
        self.assertFalse(self.nav.moving())
        self.assertEqual(len(self.goals), 2)

    def test_a_second_cancel_still_resends_a_hold_the_stack_did_not_take(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.nav.cancel()
        self.clock.now += GOAL_ACK_S + 0.1
        self.feed()
        self.assertTrue(self.nav.moving())
        self.assertEqual([g[0] for g in self.goals], ["map", "odom", "odom"], "对方一直没收：照旧隔 GOAL_ACK_S 再发")
        self.ack("global")
        self.assertFalse(self.nav.moving())

    def test_cancel_is_resent_when_the_stack_did_not_take_it(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.clock.now += GOAL_ACK_S + 0.1
        self.feed()
        self.assertTrue(self.nav.moving())
        self.assertEqual([g[0] for g in self.goals], ["map", "odom", "odom"])

    def test_startup_clear_on_an_idle_stack_sends_nothing(self):
        self.nav.cancel()
        self.assertFalse(self.nav.moving())
        self.assertEqual(self.goals, [])

    def test_external_route_survives_startup_clear_and_rejects_new_goals(self):
        self.ack("global")
        self.nav.cancel()
        with self.assertRaises(NavigationError) as e:
            self.nav.start("门口")
        self.assertEqual(e.exception.code, "foreign_goal")
        self.assertTrue(self.nav.moving())
        self.assertEqual(self.goals, [])

    def test_delayed_hold_cannot_overwrite_a_newer_route(self):
        self.nav.start("门口")
        self.ack("global")
        self.clock.now += BODY_MAX_AGE_S + 0.1
        self.nav.cancel()        # 还没发原地目标，位姿已过期
        self.ack("global")
        self.feed()
        self.assertTrue(self.nav.moving())
        self.assertEqual([g[0] for g in self.goals], ["map"])

    def test_do_not_retry_hold_if_another_publisher_appears(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.nav._exclusive = lambda: False
        self.clock.now += GOAL_ACK_S + 0.1
        self.feed()
        self.assertTrue(self.nav.moving())
        self.assertEqual([g[0] for g in self.goals], ["map", "odom"])

    def test_a_short_dropout_of_the_body_pose_does_not_forget_the_hold(self):
        """位姿短暂中断时保留已确认的原地目标。"""
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.ack("global")
        self.assertFalse(self.nav.moving())
        self.clock.now += BODY_MAX_AGE_S + 0.5
        self.assertFalse(self.nav.moving())
        self.feed()
        self.assertFalse(self.nav.moving(), "位姿回来了：对方手里还是我们的原地目标，不算在动")
        self.nav.start("门口")
        self.assertEqual(self.goals[-1][0], "map", "能再出发")

    def test_the_hold_is_forgotten_only_when_the_stack_really_restarted(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.ack("global")
        self.assertFalse(self.nav.moving())
        self.clock.now += RESTART_GAP_S + 0.1
        self.assertFalse(self.nav.moving())
        self.rid = 0                       # 重启的路线节点从 0 编号，没有目标
        self.feed(status="idle")
        self.assertFalse(self.nav.moving())
        self.ack("global")                 # 这时来的就是别处的目标
        self.assertTrue(self.nav.moving())

    def test_nothing_to_clear_when_the_stack_is_down(self):
        self.nav.start("门口")
        self.ack("global")
        self.nav.cancel()
        self.clock.now += BODY_MAX_AGE_S + 0.1
        self.assertFalse(self.nav.moving(), "栈停了：重启的规划器没有目标")


class OperatorTests(AdapterCase):
    def test_marking_goes_through_the_worker_thread(self):
        worker = BackendWorker(self.nav, self.clock, threaded=False)
        self.tick(MARK_WINDOW_S, body=(2.0, 0.0))
        token = worker.operate("mark_place", "门口")
        self.assertIsNone(worker.answer(token))
        worker.cycle()
        ok, place = worker.answer(token)
        self.assertTrue(ok)
        self.assertEqual(place["name"], "门口")
        token = worker.operate("forget_place", "厨房")
        worker.cycle()
        self.assertEqual(worker.answer(token), (False, ("unknown_place", "地名表里没有「厨房」")))
        token = worker.operate("no_such_method")
        worker.cycle()
        self.assertEqual(worker.answer(token)[1][0], "unsupported")


class PoseJumpTests(AdapterCase):
    """位姿突跳时区分短暂毛刺、持续发散和里程计重置。"""

    def setUp(self):
        super().setUp()
        self.with_places(门口=to_map(2.0, 0.0))
        self.tick(MARK_WINDOW_S, status="idle")
        self.nav.start("门口")
        self.ack("global")

    def drive(self):
        self.nav.on_velocity(0.3, 0.0, 0.1, self.clock.now)
        return self.nav.step(self.clock.now)

    def test_a_glitch_that_jumps_back_holds_the_output_then_goes_on(self):
        self.assertEqual(self.drive().velocity, (0.3, 0.0, 0.1))
        self.tick(0.2, body=(7.0, 0.0), jump=True)       # 短时跳变后恢复。
        step = self.drive()
        self.assertEqual((step.velocity, step.outcome), ((0.0, 0.0, 0.0), None), "控制器跟着跳了的位姿出的速度不交")
        self.assertIsNone(self.nav.distance_to("门口"), "跳了的位姿不给读数")
        self.assertIsNone(self.nav.unavailable_reason(), "还在等它跳回来：能力不下线，免得一个毛刺就结束动作")
        with self.assertRaises(NavigationError) as e:
            self.nav.mark_place("厨房")
        self.assertEqual(e.exception.code, "pose_untrusted")
        self.tick(0.1, jump=True)
        self.assertEqual(self.drive().velocity, (0.3, 0.0, 0.1), "跳回来了：接着交")
        self.assertIsNotNone(self.nav.distance_to("门口"))
        self.clock.now += JUMP_RECOVER_S
        self.feed()
        self.assertIsNone(self.nav.unavailable_reason(), "跳回来以后不会再认作发散")

    def test_a_jump_that_never_comes_back_ends_the_route_until_the_stack_restarts(self):
        self.tick(JUMP_RECOVER_S + 0.1, body=(-337.0, 388.0), jump=True)   # 位姿持续发散。
        step = self.drive()
        self.assertEqual(step.outcome, LOCALIZATION_LOST)
        self.assertIn("重启导航栈", step.message)
        self.tick(10.0, body=(-337.0, 388.0))
        self.assertIn("重启导航栈", self.nav.unavailable_reason(), "飞到那里稳住了也不再信，定位状态照样 LOCALIZED")
        self.assertIsNone(self.nav.localized(), "对方报着跳之前的 LOCALIZED：说不上，原地转也没用")
        state = self.nav.list_places()
        self.assertIn("跳了", state["pose_problem"])
        self.assertIn("位姿不可信", format_places(state))
        self.tick(0.5, jump=True)
        self.assertIn("重启导航栈", self.nav.unavailable_reason(), "回到原处也不算：已经认作发散了")
        self.clock.now += RESTART_GAP_S + 0.1           # 导航栈重启：机身位姿断一阵再来
        self.feed()
        self.assertIsNone(self.nav.unavailable_reason())

    # ---- 里程计重置：跳了不回来，之后对方自己重新定位上 ----

    AWAY, REANCHORED = (30.0, 30.0), (-29.0, 28.0, 0.0)

    def reset_odometry(self):
        """模拟里程计重置后位姿跳变，随后定位状态才更新。"""
        self.tick(1.0, localized=STALE)
        self.tick(JUMP_RECOVER_S + 0.1, body=self.AWAY, localized=STALE, jump=True)

    def test_an_odometry_reset_is_trusted_again_once_the_stack_relocalizes(self):
        self.reset_odometry()
        self.assertEqual(self.drive().outcome, LOCALIZATION_LOST, "在走的路线照旧按定位丢了结束")
        self.nav.cancel()
        self.assertIn("跳了", self.nav.unavailable_reason())
        self.assertIs(self.nav.localized(), False, "对方自己也说没定位上：只差定位，可以原地找")
        self.tick(20.0, body=self.AWAY, localized=STALE)
        self.assertIs(self.nav.localized(), False, "多久都一样，等对方定位")
        self.shift = self.REANCHORED                 # 对方重新定位上：odom 换了原点，map→odom 跟着换
        self.tick(RETRUST_STEADY_S - 0.5, body=self.AWAY)
        self.assertIn("跳了", self.nav.unavailable_reason(), "刚定位上，还在看它稳不稳")
        self.assertIs(self.nav.localized(), False, "这一小段也是只差定位，不是说不上：原地找位置不会当场结束")
        self.assertIsNone(self.nav.distance_to("门口"), "还没信的位姿不给读数")
        self.tick(0.6, body=self.AWAY)
        with self.assertLogs("go2_runtime.navigation.pct", "WARNING") as logs:
            self.assertIs(self.nav.localized(), True)
        self.assertIn("重新信位姿", "".join(logs.output))
        self.assertIsNone(self.nav.unavailable_reason(), "定位重新稳定后应恢复可用")
        self.assertIsNotNone(self.nav.distance_to("门口"))
        with self.assertRaises(NavigationError):
            self.nav.start("门口")                    # 还没收到原地目标的回执
        self.ack("local")
        self.nav.start("门口")                        # 又能出发

    def test_the_same_map_to_odom_after_a_reset_is_not_trusted(self):
        self.reset_odometry()
        self.tick(RETRUST_STEADY_S + 1.0, body=self.AWAY)      # 对方说 LOCALIZED 了，map→odom 还是原来那个
        self.assertIn("跳了", self.nav.unavailable_reason(), "odom 的原点变了、变换没换：算出来的位置一定是错的")
        self.shift = self.REANCHORED
        self.tick(0.1, body=self.AWAY)
        self.assertIsNone(self.nav.unavailable_reason(), "变换换了才信")

    def test_another_jump_after_the_fix_needs_another_fix(self):
        self.reset_odometry()
        self.shift = self.REANCHORED
        self.tick(RETRUST_STEADY_S - 0.5, body=self.AWAY)
        self.tick(RETRUST_STEADY_S + 1.0, body=(80.0, 30.0), jump=True)     # 刚定位上又跳了：这次定位不算
        self.assertIn("跳了", self.nav.unavailable_reason())
        self.assertIsNone(self.nav.localized(), "对方报着跳之前的 LOCALIZED：说不上")
        self.tick(1.0, body=(80.0, 30.0), localized=STALE)
        self.shift = (-79.0, 28.0, 0.0)
        self.tick(RETRUST_STEADY_S + 0.1, body=(80.0, 30.0))
        self.assertIsNone(self.nav.unavailable_reason(), "在最后一次跳变之后重新定位上才信")

    def test_a_gap_in_the_localization_state_is_not_a_new_fix(self):
        self.tick(JUMP_RECOVER_S + 0.1, body=self.AWAY, jump=True)          # 定位状态一直是 LOCALIZED
        self.shift = self.REANCHORED
        self.tick(5.0, body=self.AWAY, localized=None)                       # 定位状态断了 5 s 又来
        self.tick(RETRUST_STEADY_S + 1.0, body=self.AWAY)
        self.assertIn(
            "跳了", self.nav.unavailable_reason(), "状态断了一阵又来不是重新定位：要看到它从别的变成 LOCALIZED"
        )

    def test_walking_fast_or_a_short_dropout_is_not_a_jump(self):
        x = 0.0
        for _ in range(20):                             # 2 m/s 走 1 s
            self.clock.now += 0.05
            x += 0.1
            self.feed(body=(x, 0.0))
        self.clock.now += 0.5                           # 尽力而为的位姿丢了 0.5 s，这段又走了 1 m
        self.feed(body=(x + 1.0, 0.0), jump=True)
        self.assertEqual(self.drive().velocity, (0.3, 0.0, 0.1))
        self.assertIsNone(self.nav.list_places()["pose_problem"])


class SimStack:
    """模拟的导航栈：按 pct.py 说明里读来的行为。收目标时 request_id 加一；map 目标走 global、到 0.15 m 报 completed，
    odom 目标走 local、到了就在那里保持；控制器只朝当前目标出速度。位姿是假身体的（odom 系），map 系经 SHIFT、YAW90。
    `offset` 是 VIO 的错：报出去的位姿、控制器自己用的位姿都加上它（对方的控制器也是按 VIO 的位姿走）。"""

    def __init__(self, telemetry, clock):
        self.telemetry, self.clock = telemetry, clock
        self.nav = None
        self.rid, self.state, self.goal = 0, "idle", None    # goal：odom 系 (x, y)
        self.localized = True     # "stale"：对方在重新定位
        self.recognizes = None    # 没定位时转到这个朝向（odom 系，rad）附近对方就认出位置
        self.down = False         # True：栈没在跑，什么都不发
        self.offset = (0.0, 0.0)
        self.anchor = (0.0, 0.0)  # 最近一次认出位置时的 offset：重新定位把它收进 map→odom，之后 map 系的位置又是对的
        self.hold_speed = 0.0     # 到点以后控制器出的速度
        self.completes = True  # False：到了也不报 completed
        self.gated = (
            False  # True：不是 LOCALIZED 时控制器不出速度
        )
        self.received = []

    def publish(self, frame, x, y, yaw=0.0):
        self.received.append((frame, x, y))
        self.rid += 1
        if frame == "map":
            gx, gy = to_odom(x, y)
            self.goal, self.state = (gx + self.anchor[0], gy + self.anchor[1]), "global"
        else:
            self.goal, self.state = (x, y), "local"
        self.status()

    def foreign(self, x, y):
        self.publish("map", *to_map(x, y))

    def status(self):
        self.nav.on_route_status(json.dumps({"state": self.state, "detail": "", "request_id": self.rid}), self.clock())

    def tick(self):
        if self.down:
            return
        now, true = self.clock(), self.telemetry.pose
        pose = dict(true, x=true["x"] + self.offset[0], y=true["y"] + self.offset[1])
        if self.localized is not True and self.recognizes is not None:
            off = pose["yaw"] - self.recognizes
            if abs(math.atan2(math.sin(off), math.cos(off))) < 0.3:
                self.localized, self.anchor = True, self.offset
        if self.rid == 0 and self.state == "idle" and not self.received:
            self.status()        # 路线节点起来时发一条锁存的 idle（navigation_global_route.py:402-403）
        self.nav.on_body((pose["x"], pose["y"], 0.4), q_yaw(pose["yaw"]), now)
        self.nav.on_localization(STALE if self.localized == "stale" else
                                 "LOCALIZED" if self.localized else "UNLOCALIZED", now)
        rx, ry, _ = rotate(YAW90, (*self.anchor, 0.0))
        self.nav.on_alignment((SHIFT[0] - rx, SHIFT[1] - ry, SHIFT[2]), YAW90, now)
        if self.goal is None or (self.gated and self.localized is not True):
            self.nav.on_velocity(0.0, 0.0, 0.0, now)
            return
        dx, dy = self.goal[0] - pose["x"], self.goal[1] - pose["y"]
        if math.hypot(dx, dy) <= 0.15:
            if self.state == "global" and self.completes:
                self.state = "completed"
                self.status()
            self.nav.on_velocity(self.hold_speed, 0.0, 0.0, now)
            return
        error = math.atan2(math.sin(math.atan2(dy, dx) - pose["yaw"]), math.cos(math.atan2(dy, dx) - pose["yaw"]))
        vx = 0.0 if abs(error) > 0.6 else min(0.4, max(0.15, math.hypot(dx, dy)))
        self.nav.on_velocity(vx, 0.0, max(-0.6, min(0.6, 1.5 * error)), now)


class PctBodyTests(BodyCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.RAW = {"navigation": {"backend": "pct", "map": MAP, "places_file": f"{self._tmp.name}/places.json",
                                   "tolerance_m": 0.5}}
        super().setUp()
        self.events.clear()
        self.body.output.log = []

    def make_navigator(self):
        self.stack = SimStack(lambda: self.telemetry.pose, self.clock)
        self.stack.telemetry = self.telemetry
        table = PlaceTable(f"{self._tmp.name}/places.json", MAP)
        table.save({"门口": Place("门口", *to_map(2.0, 0.0), 0.0), "厨房": Place("厨房", *to_map(1.0, 1.5), 0.0),
                    "远处": Place("远处", *to_map(16.0, 0.0), 0.0)})
        nav = PctNavigator(table, self.stack.publish, self.clock)
        self.stack.nav = nav
        return nav

    def before_tick(self):
        self.stack.tick()
        self.body.navigation.cycle()

    def go(self, place="门口", key="n1"):
        return self.submit("navigate_place", key=key, place=place)

    def caps(self):
        return {c["capability_id"]: c for c in self.body.capabilities()}

    def test_walks_there_through_the_gate_and_holds_where_it_stopped(self):
        self.assertEqual(self.caps()["navigate_place"]["input_schema"]["properties"]["place"]["enum"],
                         ["门口", "厨房", "远处"])
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        (effect,) = record["result"]["effects"]
        self.assertEqual(effect["verdict"], "verified")
        pose = self.telemetry.pose
        self.assertLess(math.hypot(pose["x"] - 2.0, pose["y"]), 0.3, "假身体只跟着闸门放出去的速度动，真的走到了")
        frames = [g[0] for g in self.stack.received]
        self.assertEqual(frames, ["map", "odom"], "到了以后用原地目标顶掉")
        self.assertEqual(self.body.moving_sources(), [])

    def test_arrives_and_halts_while_the_controller_keeps_pushing(self):
        self.stack.hold_speed = 0.134
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertFalse(self.body.latch.latched, "正常取消不应触发停止锁存")
        mark = len(self.body.output.log)
        self.advance(1.0)
        self.assertEqual([c for c in self.body.output.log[mark:] if c["moving"]], [], "控制器的速度不转给狗")

    # ---- 逐条直通：控制器 100 Hz，节拍 20 Hz ----

    def controller(self, n, command=(0.4, 0.0, 0.0)):
        """两拍之间控制器又发了 n 条。"""
        for _ in range(n):
            self.navigator.on_velocity(*command, self.clock.now)

    def relaying(self, place="门口"):
        self.go(place)
        while self.body.records["n1"].get("phase") != "navigating":
            self.advance(0.05)
        self.advance(0.2)
        self.assertTrue(self.body.output.relaying("n1", self.clock.now))
        return len(self.body.output.log)

    def test_every_controller_command_reaches_the_dog_and_the_tick_adds_none(self):
        mark = self.relaying()
        for i in range(4):
            self.controller(4, (0.31 + 0.01 * i, 0.0, 0.0))   # 两拍之间来的 4 条
            self.advance(0.05)                                 # 这一拍里模拟的控制器再发 1 条
        sent = self.body.output.log[mark:]
        self.assertEqual(len(sent), 20, "控制器发一条、给狗一条；节拍自己不再插一条旧的")
        self.assertEqual([round(c["values"]["vx"], 2) for c in sent[:4]], [0.31] * 4)
        self.assertTrue(all(c["moving"] for c in sent))

    def test_relayed_commands_are_clamped_by_the_gate(self):
        mark = self.relaying()
        self.controller(1, (0.75, 0.0, 1.0))                   # 导航的控制器出到 0.75 m/s、1.0 rad/s
        limits = self.config.limits
        self.assertEqual(self.body.output.log[mark]["values"],
                         {"vx": limits.linear_m_s, "vy": 0.0, "wz": limits.yaw_rad_s})

    def test_a_pose_jump_stops_the_dog_with_the_very_next_controller_command(self):
        mark = self.relaying()
        self.stack.offset = (5.0, 0.0)                         # VIO 跳了 5 m
        self.stack.tick()                                      # 位姿和控制器的下一条速度到了，后端线程、节拍都还没轮到
        self.assertEqual(self.body.output.log[mark:], [{"kind": "continuous", "name": "cmd_vel_ai",
                                                         "values": {"vx": 0.0, "vy": 0.0, "wz": 0.0}, "moving": False}])

    def test_nothing_is_relayed_after_cancel_stop_or_a_stalled_tick(self):
        mark = self.relaying()
        self.clock.now += 0.3                                  # 节拍卡住 0.3 s：许可过期
        self.controller(3)
        self.assertEqual(self.body.output.log[mark:], [], "节拍没在转：不直通，go2 自己的命令超时接手")
        self.advance(0.1)
        self.assertTrue(self.moved_since(mark), "节拍回来了，接着走")
        self.body.cancel(self.brain, "n1")
        mark = len(self.body.output.log)
        self.controller(3, (0.4, 0.0, 0.0))
        self.advance(0.3)
        self.controller(3, (0.4, 0.0, 0.0))
        self.assertEqual(self.moved_since(mark), [], "取消以后控制器照样在发：一条都不给狗")

    def test_a_tripped_latch_cuts_the_relay_at_once(self):
        mark = self.relaying()
        self.body.latch.trip("test")
        self.controller(3)
        self.assertEqual(self.body.output.log[mark:], [], "锁存了：下一条控制器的速度就不发了，不等节拍")

    def moved_since(self, mark):
        return [c for c in self.body.output.log[mark:] if c["moving"]]

    def test_arrives_when_the_stack_never_reports_completed(self):
        self.stack.completes = False
        self.go("门口")
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual(record["result"]["effects"][0]["verdict"], "verified")
        self.assertEqual([g[0] for g in self.stack.received], ["map", "odom"], "到了照样用原地目标顶掉")

    def test_an_imu_heading_reset_mid_route_does_not_stop_the_walk(self):
        self.go("门口")
        self.advance(1.5)
        self.telemetry.heading_offset = 0.67      # 模拟 IMU 断流后航向重置。
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])

    def test_the_stack_relocalizing_mid_route_does_not_stop_the_walk(self):
        """路上短时重新定位不终止原动作。"""
        self.go("门口")
        self.advance(1.5)
        self.stack.localized = "stale"
        mark = len(self.body.output.log)
        self.advance(2.0)
        self.assertTrue(self.caps()["navigate_place"]["available"])
        self.assertTrue([c for c in self.body.output.log[mark:] if c["moving"]], "这 2 s 里照样在走")
        self.stack.localized = True
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])

    def test_cancel_stops_the_dog_and_overrides_the_goal(self):
        self.go("门口")
        self.advance(1.5)
        self.body.cancel(self.brain, "n1")
        self.advance(0.3)
        record = self.body.get("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("canceled", "brain_cancel", True),
                         record["message"])
        self.assertEqual(self.stack.received[-1][0], "odom")
        self.assertEqual(self.stack.state, "local")
        mark, pose = len(self.body.output.log), dict(self.telemetry.pose)
        self.advance(1.0)
        self.assertEqual([c for c in self.body.output.log[mark:] if c["moving"]], [], "取消以后假驱动收不到运动命令")
        self.assertLess(math.hypot(self.telemetry.pose["x"] - pose["x"], self.telemetry.pose["y"] - pose["y"]), 0.05)

    def test_a_goal_from_rviz_stops_the_action(self):
        self.go("门口")
        self.advance(1.5)
        self.stack.foreign(5.0, 5.0)
        before = list(self.stack.received)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "foreign_goal", False),
                         record["message"])
        self.assertEqual(self.stack.received, before)
        self.assertEqual(self.body.output.last_velocity[1:4], (0.0, 0.0, 0.0))

    def test_a_pose_glitch_mid_route_holds_the_dog_and_the_route_goes_on(self):
        self.go("门口")
        self.advance(1.5)
        self.stack.offset = (6.0, 3.0)
        mark = len(self.body.output.log)
        self.advance(0.2)
        self.assertEqual([c for c in self.body.output.log[mark:] if c["moving"]], [],
                         "控制器跟着跳了的位姿出速度，假驱动一个都收不到")
        self.stack.offset = (0.0, 0.0)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])

    def test_a_pose_that_flies_off_ends_the_route_as_localization_lost(self):
        self.go("门口")
        self.advance(1.5)
        self.stack.offset = (300.0, -400.0)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        self.assertEqual([c for c in self.body.output.log[mark:] if c["moving"]], [])
        cap = self.caps()["navigate_place"]
        self.assertFalse(cap["available"])
        self.assertIn("重启导航栈", cap["unavailable_reason"], "慢脑拿到这句就知道要请人重启导航")

    def test_only_missing_the_fix_keeps_both_capabilities_up(self):
        """只差定位（对方在重新定位）：去某地照常接、开始时先原地找位置，所以不下线；原地找位置也在。"""
        for state in (False, "stale"):
            self.stack.localized = state
            self.advance(0.2)
            caps = self.caps()
            self.assertTrue(caps["navigate_place"]["available"], state)
            self.assertTrue(caps["relocalize"]["available"], state)
        self.assertEqual(self.body.navigation.sample().localized, False)

    def test_a_stack_that_is_not_running_takes_both_offline_with_a_reason(self):
        self.stack.down = True
        self.advance(BODY_MAX_AGE_S + 0.3)
        caps = self.caps()
        for cid in ("navigate_place", "relocalize"):
            self.assertFalse(caps[cid]["available"], cid)
            self.assertIn("导航栈没在跑", caps[cid]["unavailable_reason"])
        self.stack.down = False
        self.advance(1.5)
        self.assertTrue(all(self.caps()[cid]["available"] for cid in ("navigate_place", "relocalize")))

    def test_unlocalized_walks_a_turn_at_a_time_until_the_stack_knows_where_it_is(self):
        """没有定位时按固定角度逐次转向，直到恢复定位。"""
        self.stack.localized = "stale"
        self.stack.recognizes = math.pi          # 转到朝后（两次 90°）才认得出
        self.advance(0.2)
        self.go("门口")
        record = self.until_end("n1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual(self.body.records["n1"]["seek_turns"], 2)
        self.assertEqual([g[0] for g in self.stack.received], ["map", "odom"], "定位上了才发目标")

    def test_relocalize_finds_the_position_by_turning(self):
        self.stack.localized = False
        self.stack.recognizes = -math.pi / 2     # 逆时针转第三次才朝到那边
        self.advance(0.2)
        self.submit("relocalize", key="r1")
        record = self.until_end("r1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        (effect,) = record["result"]["effects"]
        self.assertEqual((effect["effect"], effect["verdict"]), ("x-localized", "verified"))
        self.assertEqual(effect["evidence"][0]["measured"], {"localized": True, "turns": 3})
        self.assertEqual(self.stack.received, [], "原地找位置不发目标")

    def test_an_odometry_reset_is_found_again_by_turning_and_then_it_goes(self):
        """重置后通过原地转向找回定位，再执行导航。"""
        self.stack.localized = "stale"
        self.advance(0.5)
        self.stack.offset = (44.0, 0.0)
        self.advance(JUMP_RECOVER_S + 2.0)
        caps = self.caps()
        self.assertTrue(caps["relocalize"]["available"] and caps["navigate_place"]["available"], "只差定位：两个都在")
        self.stack.recognizes = math.pi
        self.submit("relocalize", key="r1")
        record = self.until_end("r1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.go("门口")
        record = self.until_end("n1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        pose = self.telemetry.pose
        self.assertLess(math.hypot(pose["x"] - 2.0, pose["y"]), 0.3, "按重新定位以后的位置真的走到了门口")

    # ---- 走在路上定位丢了：自己原地找一轮，认出来接着走----

    def test_a_relocalization_that_outlasts_the_grace_is_searched_for_and_the_route_goes_on(self):
        """丢失定位超过宽限期后原地搜索，恢复后继续路线。"""
        self.go("远处")
        self.advance(1.5)
        self.stack.localized = "stale"
        self.stack.recognizes = math.pi              # 朝后才认得出：走着（朝前）认不出，转到第二次认出来
        self.advance(RELOCALIZE_GRACE_S - 1.0)
        self.assertEqual(self.body.records["n1"]["phase"], "navigating", "宽限里不结束、不找")
        record = self.until_end("n1", limit=90.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual((self.body.records["n1"]["seek_rounds"], self.body.records["n1"]["seek_turns"]), (1, 2))
        self.assertEqual([g[0] for g in self.stack.received], ["map", "odom", "map", "odom"],
                         "清掉旧目标、认出来以后再设一次、到了再清")
        self.assertLess(math.hypot(self.telemetry.pose["x"] - 16.0, self.telemetry.pose["y"]), 0.3)

    def test_a_stack_that_stands_still_while_unlocalized_is_searched_for_before_no_progress(self):
        """控制器等待定位期间不移动，须在无进展超时前开始搜索。"""
        self.stack.gated = True
        self.go("远处")
        self.advance(1.5)
        self.stack.localized = "stale"
        self.stack.recognizes = math.pi
        stopped_at = self.telemetry.pose["x"]
        self.advance(RELOCALIZE_GRACE_S - 1.0)
        self.assertEqual(self.body.records["n1"]["phase"], "navigating", "宽限里不结束、不找")
        self.assertLess(abs(self.telemetry.pose["x"] - stopped_at), 0.3, "对方不出速度：站着等")
        self.advance(2.0)
        self.assertEqual(self.body.records["n1"]["phase"], "locating", "宽限到了：自己原地找")
        record = self.until_end("n1", limit=90.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual((self.body.records["n1"]["seek_rounds"], self.body.records["n1"]["seek_turns"]), (1, 2))
        self.assertLess(math.hypot(self.telemetry.pose["x"] - 16.0, self.telemetry.pose["y"]), 0.3)

    def test_an_odometry_reset_en_route_is_searched_for_and_the_route_goes_on(self):
        """途中重置里程计，恢复定位后继续路线。"""
        self.go("远处")
        self.advance(3.0)
        self.stack.localized = "stale"
        self.stack.offset = (15.2, 0.0)
        self.stack.recognizes = math.pi
        mark = len(self.body.output.log)
        self.advance(JUMP_RECOVER_S + 0.5)
        self.assertEqual(self.body.records["n1"]["phase"], "locating")
        self.assertEqual([c for c in self.body.output.log[mark:] if c["values"]["vx"] != 0.0], [],
                         "位姿跳了以后控制器的速度一条都不给狗，只有我们自己的转身")
        record = self.until_end("n1", limit=120.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertLess(math.hypot(self.telemetry.pose["x"] - 16.0, self.telemetry.pose["y"]), 0.3,
                        "按重新定位以后的位置走到了，不是按跳了的位姿")

    def test_a_pose_that_flies_off_while_the_stack_still_says_localized_is_not_searched(self):
        """位姿持续发散但仍报 LOCALIZED，禁止主动搜索。"""
        self.go("远处")
        self.advance(1.5)
        self.stack.offset = (300.0, -400.0)
        self.advance(JUMP_RECOVER_S + 0.5)
        mark = len(self.body.output.log)
        record = self.until_end("n1")
        self.assertEqual((record["state"], record["code"], record["halted"]), ("failed", "localization_lost", True),
                         record["message"])
        self.assertIn("跳了", record["message"])
        self.assertEqual([c for c in self.body.output.log[mark:] if c["moving"]], [])

    def test_a_reset_in_the_middle_of_the_search_does_not_end_it(self):
        """搜索过程中重置里程计时等待定位状态更新。"""
        self.stack.localized = "stale"
        self.stack.recognizes = math.pi
        self.advance(0.2)
        self.submit("relocalize", key="r1")
        self.advance(0.4)
        self.stack.offset = (44.0, 0.0)
        record = self.until_end("r1", limit=60.0)
        self.assertEqual((record["state"], record["code"], record["halted"]), ("succeeded", "completed", True),
                         record["message"])
        self.assertEqual(record["result"]["effects"][0]["evidence"][0]["measured"], {"localized": True, "turns": 2})

    def test_operator_marks_a_place_and_the_capability_follows(self):
        server = Server(self.body, self.config)
        self.addCleanup(server.pool.shutdown)
        self.advance(MARK_WINDOW_S)
        stop = threading.Event()

        def backend_thread():
            while not stop.is_set():
                self.body.navigation.cycle()
                stop.wait(0.01)

        t = threading.Thread(target=backend_thread, daemon=True)
        t.start()
        try:
            answer = server._operator("place.add", {"cmd": "place.add", "name": "充电桩"})
            listing = server._operator("place.list", {"cmd": "place.list"})
            missing = server._operator("place.add", {"cmd": "place.add"})
        finally:
            stop.set()
            t.join(1)
        self.assertTrue(answer["ok"], answer)
        self.assertIn("标好了「充电桩」", answer["message"])
        self.assertEqual([p["name"] for p in listing["state"]["places"]], ["门口", "厨房", "远处", "充电桩"])
        self.assertEqual(missing, {"ok": False, "message": "要写地名"})
        self.advance(0.2)
        self.assertEqual(self.caps()["navigate_place"]["input_schema"]["properties"]["place"]["enum"],
                         ["门口", "厨房", "远处", "充电桩"])


class _Msg:
    """够用的消息：属性按需长出来。"""

    def __getattr__(self, name):
        value = _Msg()
        setattr(self, name, value)
        return value


def _stub_ros():
    import sys
    import types
    created = {"subs": [], "pubs": [], "timers": [], "destroyed": []}

    class Node:
        def create_subscription(self, kind, topic, cb, qos):
            sub = (kind.__name__, topic, cb, qos)
            created["subs"].append(sub)
            return sub

        def create_publisher(self, kind, topic, qos):
            sent = []
            created["pubs"].append((kind.__name__, topic, qos, sent))
            return types.SimpleNamespace(publish=sent.append)

        def count_publishers(self, topic):
            return created.get("publishers", 1)

        def create_timer(self, period, cb):
            created["timers"].append((period, cb))

        def destroy_subscription(self, sub):
            created["destroyed"].append(sub[1])

        def get_clock(self):
            return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: "stamp"))

        def destroy_node(self):
            pass

    class Executor:
        def add_node(self, node):
            pass

        def spin(self):
            pass

        def shutdown(self):
            pass

    rclpy = types.ModuleType("rclpy")
    rclpy.create_node = lambda name: Node()
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = lambda **kw: dict(kw)
    qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE="reliable")
    qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile")
    qos.qos_profile_sensor_data = "sensor_data"
    executors = types.ModuleType("rclpy.executors")
    executors.SingleThreadedExecutor = Executor
    executors.ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})
    geometry = types.ModuleType("geometry_msgs.msg")
    for name in ("PoseStamped", "TransformStamped", "Twist"):
        setattr(geometry, name, type(name, (_Msg,), {}))
    nav = types.ModuleType("nav_msgs.msg")
    nav.Odometry = type("Odometry", (_Msg,), {})
    std = types.ModuleType("std_msgs.msg")
    std.String = type("String", (_Msg,), {})
    modules = {"rclpy": rclpy, "rclpy.qos": qos, "rclpy.executors": executors, "geometry_msgs": types.ModuleType("g"),
               "geometry_msgs.msg": geometry, "nav_msgs": types.ModuleType("n"), "nav_msgs.msg": nav,
               "std_msgs": types.ModuleType("s"), "std_msgs.msg": std}
    return modules, created, sys


class RosLinkTests(unittest.TestCase):
    def test_wiring_matches_the_route_node(self):
        from unittest import mock

        from go2_runtime.config import NavigationTopics
        from go2_runtime.navigation.pct import RosPctLink
        modules, created, sys = _stub_ros()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        clock = Clock()
        with mock.patch.dict(sys.modules, modules):
            link = RosPctLink(NavigationTopics(), PlaceTable(f"{tmp.name}/p.json", MAP), clock)
        subs = {topic: (kind, qos) for kind, topic, _, qos in created["subs"]}
        latched = {"depth": 1, "reliability": "reliable", "durability": "transient_local"}
        self.assertEqual(subs, {"/navigation/global_route_status": ("String", latched),
                                "/navigation/localization_state": ("String", latched),
                                "/navigation/map_to_odom": ("TransformStamped", latched),
                                "/planning/body_odom": ("Odometry", "sensor_data")},
                         "控制器的速度这时还不听")
        ((kind, topic, qos, sent),) = created["pubs"]
        self.assertEqual((kind, topic, qos), ("PoseStamped", "/move_base_simple/goal",
                                              {"depth": 1, "reliability": "reliable", "durability": "volatile"}))
        self.assertTrue(link.navigator._exclusive())
        created["publishers"] = 2
        self.assertFalse(link.navigator._exclusive())
        link._publish_goal("map", 1.0, 2.0, math.pi / 2)
        (msg,) = sent
        self.assertEqual((msg.header.frame_id, msg.header.stamp, msg.pose.position.x, msg.pose.position.y,
                          msg.pose.position.z), ("map", "stamp", 1.0, 2.0, 0.0))
        self.assertAlmostEqual(yaw_of((0.0, 0.0, msg.pose.orientation.z, msg.pose.orientation.w)), math.pi / 2)
        # 有目标才听控制器（100 Hz），清完再听一会儿就退订
        ((_, listen),) = created["timers"]
        link.navigator._goal = {"place": "x"}
        listen()
        self.assertEqual(created["subs"][-1][:2], ("Twist", "/navigation/cmd_vel"))
        self.assertEqual(created["subs"][-1][3], "sensor_data", "尽力而为：可靠、尽力而为的发布者都配得上")
        link.navigator._goal = None
        clock.now += VELOCITY_LINGER_S + 1
        listen()
        self.assertEqual(created["destroyed"], ["/navigation/cmd_vel"])


if __name__ == "__main__":
    unittest.main()
