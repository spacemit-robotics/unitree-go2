"""Ownership, velocity gate and readiness (ported from Go2 sidecar)."""
import unittest

from go2_runtime.go2.fake import JOINT_NAMES
from go2_runtime.go2.status import Go2Status
from go2_runtime.safety.gate import VelocityGate, VelocityLimits
from go2_runtime.safety.output import RELAY_LIVE_S, RELAY_PERMIT_S, Output
from go2_runtime.safety.ownership import NOT_OWNED, Ownership
from go2_runtime.safety.readiness import FakeTelemetry, issues, stopped


def status(received_at=10.0, **overrides):
    fields = dict(robot='go2-demo', ros_domain_id=1, mode='walk', protective_crouch=False, reason='',
                  navigation_enabled=False, ai_agent_enabled=True, calibration_active=False, imu_valid=True,
                  imu_age_ms=1.0, leg_errors=['', '', '', ''],
                  joints=[dict(name=n, valid=True, position_anchored=True, feedback_age_ms=1.0) for n in JOINT_NAMES])
    fields.update(overrides)
    return Go2Status.from_fields(fields, received_at)


def owned_at(t=10.0, **overrides):
    """An Ownership that adopted the operator's ai_agent handover at t."""
    ownership = Ownership(expected_domain=1, expected_robot='go2-demo', local_domain=1)
    ownership.update(status(t, **overrides))
    return ownership


class OwnershipTests(unittest.TestCase):
    def test_handover_then_own_requests_keep_the_session(self):
        ownership = Ownership()
        self.assertFalse(ownership.update(status(9.0, ai_agent_enabled=False)))
        self.assertFalse(ownership.owned)
        self.assertEqual(ownership.blockers(status(9.0, ai_agent_enabled=False), 9.1), [NOT_OWNED])
        ownership.update(status(9.2, mode='stand', reason='FixStand before walk'))
        self.assertTrue(ownership.owned, 'the operator selected ai_agent')
        self.assertEqual(ownership.session, 1)
        # Our skill request clears the node's ai_agent flag; that is expected, not a takeover.
        ownership.requested(
            "wave", status(10.0), 10.05, "FixStand started; target mode wave will start after transition"
        )
        for t, mode, reason in ((10.2, 'stand', 'FixStand before wave'), (11.2, 'wave', ''), (20.0, 'wave', '')):
            self.assertFalse(ownership.update(status(t, mode=mode, reason=reason, ai_agent_enabled=False)), (t, mode))
        self.assertTrue(ownership.owned)
        self.assertEqual((ownership.session, ownership.foreign_transitions), (1, 0))
        # Back to walk under ai_agent, then a skill that finishes back in stand.
        ownership.requested('ai_agent', status(20.0, mode='wave', ai_agent_enabled=False), 20.05)
        for t, mode, reason in ((20.2, 'stand', 'FixStand before walk'), (21.2, 'walk', '')):
            self.assertFalse(ownership.update(status(t, mode=mode, reason=reason)))
        self.assertTrue(ownership.drives(status(21.2)))
        ownership.requested('heart', status(21.2), 21.3)
        for t, mode, reason in ((21.4, 'stand', 'FixStand before heart'), (22.4, 'heart', ''),
                                (39.4, 'stand', 'skill recovery complete')):
            self.assertFalse(ownership.update(status(t, mode=mode, reason=reason, ai_agent_enabled=False)), mode)
        self.assertEqual(ownership.session, 1)

    def test_shared_supermimic_policy_does_not_grant_control(self):
        gait = 'supermimic_rough'
        for ai, navigation in [(False, False), (False, True), (True, True)]:
            with self.subTest(ai=ai, navigation=navigation):
                current = status(mode=gait, ai_agent_enabled=ai, navigation_enabled=navigation)
                ownership = Ownership()
                ownership.update(current)
                self.assertFalse(ownership.owned)
                owner = owned_at(9.8, mode=gait)
                self.assertTrue(owner.drives(status(9.9, mode=gait)))
                self.assertFalse(owner.drives(current))
                owner.update(current)
                self.assertFalse(owner.owned)

    def test_the_b_v2_policy_is_an_ai_gait_too(self):
        """The B-v2 policy also accepts AI gait commands."""
        ownership = Ownership()
        ownership.update(status(9.0, mode='b_v2_stand', ai_agent_enabled=False))
        ownership.update(status(9.2, mode='stand', reason='FixStand before b_v2_stand'))
        self.assertTrue(ownership.owned, 'the operator selected ai_agent')
        self.assertFalse(ownership.update(status(10.2, mode='b_v2_stand')), 'the AI gait arriving is not a takeover')
        self.assertEqual((ownership.session, ownership.foreign_transitions), (1, 0))
        self.assertTrue(ownership.drives(status(10.4, mode='b_v2_stand')), 'velocity on /cmd_vel_ai reaches the policy')
        # our own ai_agent request after a skill ends in b_v2_stand as well
        ownership.requested('wave', status(11.0, mode='b_v2_stand'), 11.05)
        for t, mode, reason in ((11.2, 'stand', 'FixStand before wave'), (12.2, 'wave', '')):
            self.assertFalse(ownership.update(status(t, mode=mode, reason=reason, ai_agent_enabled=False)))
        ownership.requested('ai_agent', status(20.0, mode='wave', ai_agent_enabled=False), 20.05)
        for t, mode, reason in ((20.2, 'stand', 'FixStand before b_v2_stand'), (21.2, 'b_v2_stand', '')):
            self.assertFalse(ownership.update(status(t, mode=mode, reason=reason)), (t, mode))
        self.assertTrue(ownership.drives(status(21.2, mode='b_v2_stand')))
        self.assertEqual(ownership.session, 1)

    def test_foreign_transitions_end_the_session(self):
        cases = (
            (
                "remote walk while we wave",
                "wave",
                dict(mode="stand", reason="FixStand before walk", ai_agent_enabled=False),
                "foreign_target_walk",
            ),
            ("remote picks another skill", "sit", dict(mode="heart", ai_agent_enabled=False), "foreign_mode_heart"),
            ("ai_agent flag dropped", "ai_agent", dict(mode="walk", ai_agent_enabled=False), "ai_agent_released"),
            (
                "navigation selected",
                "ai_agent",
                dict(mode="walk", ai_agent_enabled=False, navigation_enabled=True),
                "navigation_selected",
            ),
            (
                "graceful passive / fault",
                "ai_agent",
                dict(mode="stand", protective_crouch=True, reason="user requested passive"),
                "protective_crouch",
            ),
            ("passive", "wave", dict(mode="passive", ai_agent_enabled=False), "passive"),
        )
        for name, ours, foreign, rule in cases:
            with self.subTest(name):
                ownership = owned_at()
                ownership.requested(ours, status(10.0), 10.0)
                self.assertTrue(ownership.update(status(11.0, **foreign)))
                self.assertFalse(ownership.owned)
                self.assertEqual((ownership.session, ownership.last_foreign['rule']), (2, rule))
                self.assertIn(NOT_OWNED, ownership.blockers(status(11.0, **foreign), 11.1))

    def test_operator_reselecting_ai_agent_starts_the_next_session_at_once(self):
        ownership = owned_at()
        ownership.requested('sit', status(10.0), 10.0)
        ownership.update(status(11.2, mode='sit', ai_agent_enabled=False))
        self.assertTrue(ownership.update(status(12.0, mode='sit', reason='sit recovery before walk')))
        self.assertEqual((ownership.last_foreign['rule'], ownership.owned, ownership.session),
                         ('ai_agent_reselected', True, 2), 'one epoch change for the brain, not two')
        self.assertEqual(ownership.expectation.request, 'ai_agent')

    def test_snapshots_in_flight_during_our_request_are_not_a_takeover(self):
        ownership = owned_at()
        ownership.requested('wave', status(10.0), 10.10)
        self.assertFalse(ownership.update(status(10.12)), 'sampled before the node handled our request')
        self.assertTrue(ownership.owned)
        self.assertTrue(ownership.update(status(10.6)), 'still the old state a status period later: someone else')

    def test_a_reply_settles_earlier_unanswered_requests_that_may_still_show(self):
        """go2 按顺序处理 set_mode：站立拿到回复，前面没回复的招手已经处理过，它的样子过了宽限期也还是我们的。"""
        ownership = owned_at()
        stand = dict(mode='stand', ai_agent_enabled=False)
        ownership.requested('stand', status(10.0), 10.0)
        ownership.update(status(10.5, **stand))
        ownership.requested('wave', status(11.0, **stand), 11.0, unconfirmed=True)
        self.assertEqual(ownership.unanswered(), ['wave'])
        ownership.requested('stand', status(12.0, **stand), 12.0)
        self.assertEqual(ownership.unanswered(), [])
        self.assertFalse(ownership.update(status(12.6, mode='wave', ai_agent_enabled=False)))
        self.assertFalse(ownership.update(status(13.0, mode='wave', ai_agent_enabled=False,
                                                 reason='lowering wave paw before recovery')))
        self.assertFalse(ownership.update(status(13.5, **stand)))
        self.assertFalse(ownership.expectation.catching_up, 'stood up: the stand has been carried out')
        self.assertTrue(ownership.update(status(14.0, mode='wave', ai_agent_enabled=False)), 'waving again: not ours')

    def test_unanswered_requests_are_settled_in_order(self):
        ownership = owned_at()
        stand = dict(mode='stand', ai_agent_enabled=False)
        ownership.requested('stand', status(10.0), 10.0)
        ownership.update(status(10.5, **stand))
        ownership.requested('sit', status(11.0, **stand), 11.0, unconfirmed=True)
        ownership.requested('stand', status(11.5, **stand), 11.5, unconfirmed=True)
        ownership.requested('stand', status(11.6, **stand), 11.6, unconfirmed=True)   # once is enough
        self.assertEqual(ownership.unanswered(), ['stand', 'sit'])
        self.assertFalse(ownership.update(status(13.0, mode='sit', ai_agent_enabled=False)))
        self.assertEqual(ownership.unanswered(), ['stand'], 'sitting: the sit was handled, the stand is next')
        self.assertFalse(ownership.update(status(14.0, mode='sit', ai_agent_enabled=False,
                                                 reason='sit recovery before stand')))
        self.assertEqual((ownership.unanswered(), ownership.take_late()), ([], 'stand'))
        self.assertTrue(ownership.owned)

    def test_origin_mode_is_allowed_only_until_left(self):
        ownership = owned_at()
        ownership.requested('wave', status(10.0), 10.0)
        ownership.update(status(11.2, mode='wave', ai_agent_enabled=False))
        ownership.requested('heart', status(11.2, mode='wave', ai_agent_enabled=False), 11.3)
        self.assertFalse(ownership.update(status(11.4, mode='wave', ai_agent_enabled=False)))
        self.assertFalse(
            ownership.update(status(11.6, mode="stand", reason="FixStand before heart", ai_agent_enabled=False))
        )
        self.assertTrue(ownership.update(status(11.8, mode='wave', ai_agent_enabled=False)), 'back to wave: not ours')

    def test_stale_reason_after_a_no_op_stand_is_ignored(self):
        ownership = owned_at()
        ownership.requested('wave', status(10.0), 10.0)
        ownership.update(status(10.2, mode='stand', reason='FixStand before wave', ai_agent_enabled=False))
        before = status(10.4, mode='stand', reason='FixStand before wave', ai_agent_enabled=False)
        ownership.update(before)
        ownership.requested('stand', before, 10.5, 'already in requested mode')
        stale = status(11.0, mode='stand', reason='FixStand before wave', ai_agent_enabled=False)
        self.assertFalse(ownership.update(stale))
        self.assertEqual((ownership.reason(stale), ownership.phase(stale)), ('', 'idle'))
        self.assertTrue(ownership.owned)
        ownership.update(status(12.0, mode='crouch', ai_agent_enabled=False, reason=''))   # not allowed: ends it
        self.assertFalse(ownership.owned)

    def test_a_leg_error_blocks_only_when_two_statuses_in_a_row_report_it(self):
        # One transient serial timeout can span a single 5 Hz status sample.
        ownership = owned_at()
        timeout = ['', 'smallcore GET reply timeout', '', '']
        blip = status(10.2, leg_errors=timeout)
        self.assertEqual(ownership.blockers(blip, 10.25), [], 'one status with a leg error is a blip')
        self.assertEqual(ownership.blockers(blip, 10.3), [], 'the same status asked again is not a second one')
        self.assertEqual(ownership.blockers(status(10.4), 10.45), [])
        self.assertEqual(ownership.blockers(status(10.6, leg_errors=timeout), 10.65), [], 'not in a row: a new blip')
        with self.assertLogs('go2_runtime.safety.ownership', 'WARNING') as logs:
            second = status(10.8, leg_errors=['', '', 'reconnect failed', ''])
            self.assertEqual(ownership.blockers(second, 10.85), ['go2_leg_error'], 'two in a row: a fault')
            self.assertEqual(ownership.blockers(status(11.0, leg_errors=timeout), 11.05), ['go2_leg_error'])
        self.assertEqual(len(logs.output), 1, 'logged once when it becomes a fault')
        self.assertIn('reconnect failed', logs.output[0])
        self.assertEqual(ownership.blockers(status(11.2), 11.25), [], 'a clean status clears it')

    def test_blockers_name_the_root_cause_first(self):
        ownership = owned_at()
        self.assertEqual(ownership.blockers(None, 10.0), ['go2_status_missing'])
        self.assertEqual(ownership.blockers(status(), 10.1), [])
        self.assertEqual(ownership.blockers(status(), 10.79), [], '5 Hz status: half a second is still fresh')
        self.assertEqual(ownership.blockers(status(), 10.85), ['go2_status_stale'])
        self.assertEqual(ownership.blockers(status(mode='stand', protective_crouch=True), 10.1)[0], 'protective_crouch')
        self.assertEqual(ownership.blockers(status(imu_valid=False), 10.1), ['go2_imu_invalid'])
        bad_joint = [
            dict(name=n, valid=n != "RR_calf_joint", position_anchored=True, feedback_age_ms=1.0) for n in JOINT_NAMES
        ]
        self.assertEqual(ownership.blockers(status(joints=bad_joint), 10.1), ['go2_joint_feedback_invalid'])
        self.assertEqual(ownership.blockers(status(calibration_active=True), 10.1)[0], 'go2_calibration_active')
        self.assertEqual(ownership.blockers(status(ros_domain_id=2), 10.1)[0], 'ros_domain_mismatch')
        self.assertEqual(ownership.blockers(status(robot='go2-other'), 10.1), ['go2_robot_mismatch'])
        local = Ownership(expected_domain=1, local_domain=0)
        self.assertEqual(local.blockers(None, 10.0), ['ros_domain_mismatch', 'go2_status_missing'],
                         'ROS_DOMAIN_ID unset: we would never hear the node, say why')
        self.assertEqual(ownership.velocity_blockers(status(mode='stand', reason='FixStand before walk'), 10.1),
                         ['skill_running'])
        self.assertEqual(ownership.velocity_blockers(status(mode='heart', ai_agent_enabled=False), 10.1)[-1],
                         'skill_running')
        self.assertEqual(ownership.velocity_blockers(status(mode='sit', ai_agent_enabled=False), 10.1), [],
                         'a held pose can take the next request')


class VelocityGateTests(unittest.TestCase):
    def test_forwarding_rules(self):
        gate = VelocityGate(VelocityLimits(linear_m_s=.5, lateral_m_s=.3, yaw_rad_s=.8))
        self.assertEqual(gate.forward((.2, 0, 0), .0, 'e1', False), ((0.0, 0.0, 0.0), 'never_opened'))
        gate.open_for('k1', 'e1')
        self.assertEqual(gate.forward((.2, 0, .1), .05, 'e1', False), ((.2, 0, .1), 'open'))
        self.assertEqual(gate.forward((.9, .9, 9), .05, 'e1', False), ((.5, .3, .8), 'open'))
        self.assertEqual(gate.forward((.2, 0, 0), .5, 'e1', False)[1], 'planner_command_stale')
        self.assertEqual(gate.forward((.2, 0, 0), .05, 'e2', False)[1], 'epoch_changed')
        self.assertEqual(gate.forward((float('nan'), 0, 0), .05, 'e1', False)[1], 'planner_command_invalid')
        self.assertEqual(gate.forward((.2, 0, 0), .05, 'e1', True)[1], 'stop_latched')
        gate.close('done')
        self.assertEqual(gate.forward((.2, 0, 0), .05, 'e1', False), ((0.0, 0.0, 0.0), 'done'))


class _Link:
    def __init__(self, clock=lambda: 10.0):
        self.clock = clock
        self.sent = []

    def status(self):
        return status(self.clock())

    def send_velocity(self, source, vx, vy, yaw):
        self.sent.append((source, vx, vy, yaw))


class _Latch:
    latched = False


class OutputRelayTests(unittest.TestCase):
    """直通（safety/output.py）：功能节点线程里来的速度逐条过闸门；准不准由节拍每拍续的许可定，不准时什么都不发。"""

    def setUp(self):
        self.link, self.latch, self.gate = _Link(), _Latch(), VelocityGate(VelocityLimits(0.5, 0.3, 0.8))
        self.out = Output(self.link, self.latch, owned_at(), self.gate, self.link.clock)
        self.gate.open_for("a1", "e1")

    def relay(self, command=(0.4, 0.0, 0.1), now=10.01, epoch="e1", age=0.0):
        return self.out.relay(command, epoch, now, age)

    def test_nothing_goes_out_without_a_permit(self):
        self.assertEqual(self.relay(), "relay_not_permitted")
        self.assertEqual(self.link.sent, [])
        self.assertFalse(self.out.relaying("a1", 10.02))

    def test_a_permitted_command_goes_out_at_once_and_clamped(self):
        self.out.allow_relay("a1", 10.0)
        self.assertEqual(self.relay((0.75, 0.0, 1.0)), "open")
        self.assertEqual(self.relay((0.2, 0.0, -0.1), now=10.02), "open")
        self.assertEqual(self.link.sent, [("ai_agent", 0.5, 0.0, 0.8), ("ai_agent", 0.2, 0.0, -0.1)],
                         "导航要 0.75 m/s、1.0 rad/s：按本体限幅裁（S-9）")
        self.assertTrue(self.out.relaying("a1", 10.05))
        self.assertTrue(self.out.relaying("a1", 10.015), "节拍这一拍开头取的时刻比刚直通的那条早一点：照样算在直通")
        self.assertFalse(self.out.relaying("a2", 10.05), "别的动作不算")
        self.assertFalse(self.out.relaying("a1", 10.02 + RELAY_LIVE_S + 0.01), "停发了：节拍接手")

    def test_the_permit_lapses_when_the_tick_stops_renewing_it(self):
        self.out.allow_relay("a1", 10.0)
        self.assertEqual(self.relay(now=10.0 + RELAY_PERMIT_S + 0.01), "relay_not_permitted", "节拍卡住了：不再直通")
        self.assertEqual(self.link.sent, [])
        self.out.allow_relay("a1", 10.5)
        self.assertEqual(self.relay(now=10.51), "open")
        self.assertEqual(self.relay(now=10.499), "open", "回调线程先取了时刻、节拍后给的许可：照样算")

    def test_anything_the_tick_sends_withdraws_the_permit(self):
        for send in (lambda: self.out.zero("halt", 10.01),
                     lambda: self.out.velocity("a1", (0.1, 0.0, 0.0), "e1", 10.01)):
            self.out.allow_relay("a1", 10.0)
            send()
            sent = len(self.link.sent)
            self.assertEqual(self.relay(now=10.02), "relay_not_permitted")
            self.assertEqual(len(self.link.sent), sent, "节拍出零（或自己发了一条）以后，后面没有直通的速度跟出来")

    def test_the_gate_checks_every_relayed_command_and_a_refusal_sends_nothing(self):
        def refused(expect, **relay):
            self.out.allow_relay("a1", 10.0)
            self.assertEqual(self.relay(**relay), expect)
            self.assertEqual(self.link.sent, [], f"{expect}：不发（出零是节拍的事）")

        refused("epoch_changed", epoch="e2")
        refused("planner_command_stale", age=0.31)
        refused("planner_command_stale", age=-0.5)
        refused("planner_command_invalid", command=(float("nan"), 0.0, 0.0))
        self.latch.latched = True
        refused("stop_latched")
        self.latch.latched = False
        self.gate.open_for("a2", "e1")
        refused("gate_not_owned_by_action")
        self.gate.close("action_canceled")
        refused("action_canceled")


class OutputRelayThreadTests(unittest.TestCase):
    """真的两个线程：功能节点的线程不停地直通，节拍线程给许可、出零。出零以后、下次给许可之前，不能有速度跟出来。"""

    def test_no_relayed_command_follows_a_zero_from_the_tick(self):
        import threading
        import time

        link, latch, gate = _Link(time.monotonic), _Latch(), VelocityGate(VelocityLimits(0.5, 0.3, 0.8))
        out = Output(link, latch, owned_at(time.monotonic()), gate, time.monotonic)
        gate.open_for("a1", "e1")
        done = threading.Event()

        def controller():
            while not done.is_set():
                out.relay((0.4, 0.0, 0.0), "e1", time.monotonic())
                time.sleep(0.0001)       # 让出 GIL：节拍线程才轮得到

        thread = threading.Thread(target=controller, daemon=True)
        thread.start()
        try:
            relayed = 0
            for _ in range(60):
                out.allow_relay("a1", time.monotonic())
                time.sleep(0.002)
                out.zero("halt")
                n = len(link.sent)
                self.assertEqual(link.sent[n - 1][1:], (0.0, 0.0, 0.0))
                time.sleep(0.002)
                self.assertEqual(len(link.sent), n, "节拍出零以后又有直通的速度发出去了")
                relayed += sum(1 for c in link.sent if c[1] != 0.0)
                del link.sent[:]
            self.assertGreater(relayed, 60, "这个测试里直通确实在发")
        finally:
            done.set()
            thread.join(1.0)


class ReadinessTests(unittest.TestCase):
    def test_fresh_still_body_is_ready_and_stopped(self):
        body = FakeTelemetry()
        self.assertEqual(issues(body.snapshot(20.0), 20.0), [])
        self.assertTrue(stopped(body.snapshot(20.0), 20.0))
        body.speed_m_s = .2
        self.assertFalse(stopped(body.snapshot(20.0), 20.0))
        body.stale = True
        self.assertEqual(issues(body.snapshot(20.0), 20.0), ['body_imu_unhealthy', 'joint_feedback_stale'])
