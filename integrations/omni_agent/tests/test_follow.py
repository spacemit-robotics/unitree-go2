# SPDX-License-Identifier: Apache-2.0
"""Exercise the same leases and gate as the physical link, without ROS."""
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

from test_body import BodyCase

from go2_runtime.go2.ros import RosGo2


class FollowLink:
    def __init__(self, link):
        self.ticket, self.enabled, self.busy, self.ack, self.grant = 123, False, False, True, True
        self.sent, self.sample, self.error = [], None, ""
        original, last = link.status, [None, None]

        def status():
            s = original()
            if s is None:
                return None
            # One object per published status, as on the real link: ownership tells them apart by identity.
            key = (s, self.ticket, self.grant, self.busy, self.enabled)
            if last[0] is None or last[0][0] is not s or last[0][1:] != key[1:]:
                last[:] = key, replace(s, follow_ticket=self.ticket if s.ai_agent_enabled and self.grant else 0,
                                       follow_ready=True, follow_busy=self.busy,
                                       follow_start_ns=10 if self.enabled else 0, follow_agent=self.enabled)
            return last[1]

        link.status = status
        link.send_follow = self.send
        link.follow_error = lambda since: self.error
        link.follow_sample = lambda session: self.sample if session == 10 else None

    def send(self, ticket, enable, msg=None, velocity=None):
        self.sent.append((ticket, enable, velocity))
        if ticket == self.ticket and self.ack:
            self.enabled = enable
            if not enable:
                self.ticket += 1


class FollowTests(BodyCase):
    AI_GAIT = "walk"

    def make_navigator(self):
        self.follow = FollowLink(self.go2)
        return None

    def start(self):
        self.submit("follow_person")
        self.advance(0.15)
        self.assertTrue(self.follow.enabled)
        self.assertIn("follow", self.body.moving_sources())
        self.assertFalse(self.body.state()["stopped"])

    def test_follow_limits_and_cancel_leave_ai_owned(self):
        self.start()
        self.follow.sample = (object(), (3.0, 0.0, -4.0), 0.02)
        self.advance(0.05)
        limits = self.body.gate.limits
        self.assertEqual(self.follow.sent[-1], (123, True, (limits.linear_m_s, 0.0, -limits.yaw_rad_s)))
        self.follow.sample = (object(), (0.5, 0.0, 0.0), 0.26)
        self.advance(0.05)
        self.assertEqual(self.follow.sent[-1][-1], (0.0, 0.0, 0.0))
        self.body.cancel(self.brain, "a1")
        self.assertFalse(self.follow.enabled)
        self.assertFalse(self.body.gate.open)
        self.rejected("busy", self.submit, "stand", "a2")
        result = self.until_end()
        self.assertTrue(result["halted"])
        self.assertEqual(result["state"], "canceled")
        self.assertTrue(self.body.ownership.owned)
        self.assertEqual([r[1] for r in self.go2.requests], ["ai_agent"])
        self.assertFalse(self.body.moving_sources())
        count = len(self.follow.sent)
        self.body.output.zero("idle")
        self.assertEqual(len(self.follow.sent), count)
        self.submit("follow_person", "a3")
        self.advance(0.05)
        self.assertEqual(self.follow.sent[-1][0], 124)

    def test_follow_after_a_skill_returns_to_ai_walk_first(self):
        """站起、坐下、打招呼之后运控不在 AI 档：2026-12-23 实机上因此拒绝了一次“跟着我”。"""
        for i, skill in enumerate(("stand", "sit", "wave")):
            with self.subTest(skill):
                self.submit(skill, f"s{i}")
                self.assertEqual(self.until_end(f"s{i}")["state"], "succeeded")
                self.assertFalse(self.go2.status().ai_agent_enabled)
                self.follow.ticket, self.follow.sent = self.follow.ticket + 100, []
                self.submit("follow_person", f"f{i}")
                self.assertEqual(self.go2.requests[-1][1], "ai_agent")
                self.advance(6)
                self.assertTrue(self.follow.enabled)
                self.assertEqual({ticket for ticket, *_ in self.follow.sent}, {self.follow.ticket})
                self.assertEqual(self.body.get(f"f{i}")["state"], "running")
                self.body.cancel(self.brain, f"f{i}")
                self.assertTrue(self.until_end(f"f{i}")["halted"])

    def test_cancel_while_getting_up_never_starts_following(self):
        self.submit("sit", "s")
        self.until_end("s")
        self.submit("follow_person")
        self.advance(0.3)
        self.body.cancel(self.brain, "a1")
        ended = self.until_end(limit=2)
        self.assertEqual((ended["state"], ended["halted"]), ("canceled", True))
        self.advance(6)
        self.assertEqual(self.follow.sent, [])
        self.assertTrue(self.body.ownership.owned)

    def test_no_ai_walk_no_follow(self):
        self.submit("stand", "s")
        self.until_end("s")
        self.follow.grant = False
        self.submit("follow_person")
        ended = self.until_end(limit=12)
        self.assertEqual((ended["state"], ended["code"], ended["message"]), ("failed", "timeout", "等不到进入走路"))
        self.assertEqual(self.follow.sent, [])

    def test_navigation_priority_and_no_automatic_restart(self):
        self.follow.busy = True
        error = self.rejected("unavailable", self.submit, "follow_person")
        self.assertIn("退出导航", error.message)
        self.follow.busy = False
        self.start()
        self.follow.busy = True
        self.advance(0.15)
        self.assertFalse(self.follow.enabled)
        self.follow.busy = False
        self.advance(0.3)
        self.assertFalse(self.follow.enabled)
        self.assertTrue(self.body.ownership.owned)

    def test_no_restart_on_session_loss(self):
        self.start()
        self.follow.ticket += 1
        self.follow.enabled = False
        self.advance(0.5)
        ended = self.body.get("a1")
        self.assertEqual((ended["state"], ended["message"]), ("failed", "双目跟随中断了"))
        self.assertFalse(self.follow.enabled)

    def test_failure_carries_the_reason_the_follow_service_gave(self):
        self.start()
        self.follow.error = "跟随服务 camera_mpp_publisher 已退出"
        self.follow.ticket += 1
        self.follow.enabled = False
        ended = self.until_end(limit=2)
        self.assertEqual((ended["state"], ended["code"], ended["message"], ended["halted"]),
                         ("failed", "follow_unavailable", self.follow.error, True))
        self.assertEqual([d["state"] for n, d in self.events if n == "action.state"], ["running"])

    def test_not_entered_in_time_fails(self):
        self.follow.ack = False
        self.submit("follow_person")
        self.advance(1.4)
        self.assertEqual(self.body.get("a1")["state"], "running")
        ended = self.until_end(limit=4)
        self.assertEqual((ended["state"], ended["code"], ended["message"]), ("failed", "timeout", "双目跟随没有启动"))

    def test_reaching_the_limit_is_not_a_failure(self):
        self.start()
        self.body.records["a1"]["max_duration_s"] = 5.0
        ended = self.until_end(limit=6)
        self.assertEqual((ended["state"], ended["code"], ended["halted"]), ("succeeded", "completed", True))
        self.assertFalse(self.follow.enabled)
        self.assertTrue(self.body.ownership.owned)

    def test_the_limit_never_reports_success_while_still_moving(self):
        self.start()
        self.body.records["a1"]["max_duration_s"] = 5.0
        self.follow.ack = False
        ended = self.until_end(limit=8)
        self.assertEqual((ended["state"], ended["code"], ended["halted"]), ("failed", "cancel_timeout", False))

    def test_remote_takeover(self):
        self.start()
        self.go2.set_mode("walk")
        self.advance(0.4)
        self.assertFalse(self.body.ownership.owned)
        self.assertFalse(self.follow.enabled)
        self.assertFalse(self.body.latch.latched)
        self.assertEqual(self.body.get("a1")["code"], "ownership_lost")
        self.assertEqual(self.go2.requests[-1][1], "walk")

    def test_remote_takeover_while_walking_is_not_an_emergency_stop(self):
        """2026-12-23 实机：接管时狗还在走，动作报没停住，大脑升级成急停，要操作员解锁。"""
        for i, mode in enumerate(("walk", "passive")):
            with self.subTest(mode):
                self.go2.set_mode("ai_agent")
                self.advance(3)
                self.submit("follow_person", f"a{i}")
                self.advance(0.15)
                self.follow.sample = (object(), (0.5, 0.0, 0.0), 0.02)
                still = self.telemetry.snapshot
                self.telemetry.snapshot = lambda now: replace(still(now), speed_m_s=0.5, stable_since=None)
                self.advance(0.2)
                self.assertGreater(self.follow.sent[-1][-1][0], 0)
                self.go2.set_mode(mode)
                self.advance(0.4)
                self.telemetry.snapshot = still
                end = self.ends()[-1]
                self.assertEqual((end["state"], end["code"], end["halted"]), ("canceled", "ownership_lost", True))
                self.assertFalse(self.body.latch.latched)
                self.assertFalse(self.stops)

    def test_stop_pending_does_not_report_halted(self):
        self.start()
        self.follow.ack = False
        self.body.cancel(self.brain, "a1")
        end = self.until_end(limit=2)
        self.assertFalse(end["halted"])
        self.assertFalse(self.body.state()["motion_ready"])
        self.assertIn("follow", self.body.moving_sources())
        self.assertFalse(self.follow.sent[-1][1])

    def test_latch_revokes_without_next_tick(self):
        self.start()
        self.body.latch.trip("stop")
        self.body.gate.close("stop")
        self.body.output.zero("stop_latched")
        self.assertFalse(self.follow.enabled)
        self.advance(0.1)
        self.assertFalse(self.follow.enabled)

    def test_delayed_session_accepts_only_current_observations(self):
        self.follow.ack = False
        ros = RosGo2.__new__(RosGo2)
        ros.node = Mock()
        ros.node.get_clock().now().nanoseconds = 2_000_000_000
        ros._follow_sample = None
        self.go2.follow_sample = ros.follow_sample
        self.submit("follow_person")
        self.advance(0.5)
        self.assertGreater(len(self.follow.sent), 1)
        self.assertTrue(all(enabled and v == (0, 0, 0) for _, enabled, v in self.follow.sent))

        # The controller acknowledges the grant after several heartbeats.
        self.follow.enabled = True
        header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=990_000_000))
        twist = SimpleNamespace(linear=SimpleNamespace(x=0.14, y=0.0), angular=SimpleNamespace(z=0.0))
        for session, expected in ((9, 0.0), (10, 0.14)):
            ros._on_follow(SimpleNamespace(header=header, start_ns=session, observation_ns=1_980_000_000, twist=twist))
            self.advance(0.05)
            self.assertEqual(self.follow.sent[-1], (123, True, (expected, 0.0, 0.0)))

    def test_ros_preserves_stamps_and_drops_foreign_session(self):
        link = RosGo2.__new__(RosGo2)
        link.node = Mock()
        link.node.get_clock().now().nanoseconds = 1_000_000_000
        v = SimpleNamespace(linear=SimpleNamespace(x=1.0, y=0.0), angular=SimpleNamespace(z=0.0))
        frame = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=990_000_000)),
                                start_ns=10, observation_ns=900_000_000, twist=v)
        link._on_follow(frame)
        self.assertIsNone(link.follow_sample(11))
        msg, _, age = link.follow_sample(10)
        self.assertAlmostEqual(age, 0.1)
        link._follow_type = lambda: SimpleNamespace(command=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(), angular=SimpleNamespace())))
        link._follow_pub = Mock()
        link.send_follow(123, True, msg, (0.5, 0.0, 0.0))
        out = link._follow_pub.publish.call_args.args[0]
        self.assertEqual(out.command.header, frame.header)
        self.assertEqual(out.command.observation_ns, frame.observation_ns)
        self.assertEqual(out.command.twist.linear.x, 0.5)
        self.assertEqual(v.linear.x, 1.0)


class ConfirmedFollowTests(BodyCase):
    AI_GAIT = "walk"
    RAW = {"follow": {"risk_class": "elevated", "max_duration_s": 60}}

    def make_navigator(self):
        FollowLink(self.go2)
        return None

    def test_site_can_ask_for_confirmation(self):
        described = next(c for c in self.body.capabilities() if c["capability_id"] == "follow_person")
        self.assertEqual((described["risk_class"], described["max_duration_s"]), ("elevated", 60))
