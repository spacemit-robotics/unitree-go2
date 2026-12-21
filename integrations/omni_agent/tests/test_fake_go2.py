"""The fake Go2 follows the observable controller protocol."""
import json
import unittest

from go2_runtime.go2.fake import FakeGo2, JOINT_NAMES
from go2_runtime.go2.status import Go2Status, pending_target, phase_of, transitional


def modes(go2):
    s = go2.status()
    return s.mode, s.reason


class StatusParsingTests(unittest.TestCase):
    SAMPLE = dict(robot='go2-demo', ros_domain_id=1, board_profile='new_usbmotor', backend='serial', mode='walk',
                  protective_crouch=False, reason='', navigation_enabled=False, ai_agent_enabled=True,
                  calibration_active=False, imu_valid=True, imu_age_ms=0.8,
                  joints=[dict(name=n, valid=True, position_anchored=True, feedback_age_ms=1.5) for n in JOINT_NAMES],
                  leg_errors=['', '', '', ''])

    def test_parses_the_node_json(self):
        status = Go2Status.from_json(json.dumps(self.SAMPLE), 5.0)
        self.assertEqual((status.mode, status.ai_agent_enabled, status.ros_domain_id, status.received_at),
                         ('walk', True, 1, 5.0))
        self.assertTrue(status.joints_ok)
        self.assertEqual(status.leg_faults, ())
        self.assertEqual(status.as_dict()['joints_valid'], 12)

    def test_malformed_bodies_raise(self):
        for broken in ('not json', '[]', json.dumps({**self.SAMPLE, 'ai_agent_enabled': 1}),
                       json.dumps({k: v for k, v in self.SAMPLE.items() if k != 'mode'}),
                       json.dumps({**self.SAMPLE, 'ros_domain_id': '1'}),
                       json.dumps({**self.SAMPLE, 'joints': [dict(name='x')]}),
                       json.dumps({**self.SAMPLE, 'leg_errors': [None]})):
            with self.subTest(broken=broken[:40]), self.assertRaises(ValueError):
                Go2Status.from_json(broken, 0.0)

    def test_reason_vocabulary(self):
        self.assertEqual(pending_target('FixStand before wave'), 'wave')
        self.assertEqual(pending_target('skill recovery complete; FixStand before walk'), 'walk')
        self.assertEqual(pending_target('sit recovery before stand'), 'stand')
        self.assertEqual(pending_target('finishing motion before crouch'), 'crouch')
        self.assertEqual(pending_target('lowering wave before supermimic_rough'), 'supermimic_rough')
        self.assertIsNone(pending_target('flip complete; FixStand before Walk'), 'flip recovery is not a request')
        self.assertIsNone(pending_target('skill recovery complete'))
        for reason in ('lowering wave paw before recovery', 'BackStandEnd before FreeWalk',
                       'flip recovery; Walk for 2 s before FixStand', 'waiting for LeggedStand body settle'):
            self.assertTrue(transitional(reason), reason)
        for reason in (
            "",
            "skill recovery complete",
            "exit gait complete; FixStand",
            "body IMU stale; holding last verified command",
        ):
            self.assertFalse(transitional(reason), reason)
        self.assertEqual(phase_of('sit', False, ''), 'holding')
        self.assertEqual(phase_of('sit', False, 'sit recovery before stand'), 'running')
        self.assertEqual(phase_of('heart', False, ''), 'running')
        self.assertEqual(phase_of('stand', True, 'user requested passive'), 'recovering')
        self.assertEqual(phase_of('walk', False, ''), 'idle')


class FakeGo2Tests(unittest.TestCase):
    def test_status_is_published_at_5_hz_not_on_change(self):
        go2 = FakeGo2(now=0.0)
        boot = go2.status()
        self.assertEqual((boot.mode, boot.ai_agent_enabled, boot.navigation_enabled, boot.received_at),
                         ('passive', False, False, 0.0))
        reply = go2.set_mode('ai_agent')
        self.assertTrue(reply.accepted and 'FixStand' in reply.message)
        self.assertIs(go2.status(), boot, 'nothing is published until the next 200 ms tick')
        go2.advance(0.19)
        self.assertIs(go2.status(), boot)
        go2.advance(0.02)
        queued = go2.status()
        self.assertAlmostEqual(queued.received_at, 0.2, places=6)
        self.assertEqual((queued.mode, queued.reason, queued.ai_agent_enabled), ('stand', 'FixStand before walk', True))
        go2.advance(1.0)
        self.assertEqual(modes(go2), ('walk', ''))

    def test_flags_follow_the_last_accepted_request(self):
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        self.assertTrue(go2.status().ai_agent_enabled)
        self.assertFalse(go2.set_mode('nonsense').accepted)
        self.assertFalse(go2.set_mode('rollover').accepted, 'rollover needs a tilted body')
        go2.advance(0.2)
        self.assertTrue(go2.status().ai_agent_enabled, 'rejected requests change nothing')
        self.assertTrue(go2.set_mode('ai_agent').accepted)
        self.assertEqual(go2.requests[-1][3], 'already in requested mode')
        self.assertTrue(go2.set_mode('wave').accepted)
        go2.advance(0.2)
        self.assertFalse(
            go2.status().ai_agent_enabled, "any other accepted request clears the flag, our skills included"
        )
        self.assertTrue(go2.set_mode('navigation').accepted)
        go2.advance(0.2)
        self.assertEqual((go2.status().navigation_enabled, go2.status().ai_agent_enabled), (True, False))

    def test_passive_direct_brakes_and_passive_clears_both_flags(self):
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        self.assertEqual(go2.set_mode('passive_direct').message, 'passive requested')
        go2.advance(0.2)
        crouching = go2.status()
        self.assertEqual((crouching.mode, crouching.protective_crouch, crouching.reason),
                         ('stand', True, 'user requested passive'))
        self.assertFalse(go2.set_mode('stand').accepted, 'requests are refused during the crouch')
        go2.advance(1.0)
        final = go2.status()
        self.assertEqual((final.mode, final.protective_crouch, final.ai_agent_enabled, final.navigation_enabled),
                         ('passive', False, False, False))
        self.assertTrue(final.reason.startswith('protective crouch complete'))

    def test_graceful_passive_finishes_the_sit_exit_first(self):
        go2 = FakeGo2()
        go2.set_mode("sit")
        go2.advance(1.2)
        self.assertEqual(modes(go2), ('sit', ''))
        go2.set_mode("passive")
        go2.advance(0.2)
        self.assertEqual(modes(go2), ('sit', 'sit recovery before stand'))
        self.assertFalse(go2.status().protective_crouch)
        go2.advance(3.6)
        self.assertEqual((go2.status().mode, go2.status().protective_crouch), ('stand', True))
        go2.advance(1.2)
        self.assertEqual(go2.status().mode, 'passive')

    def test_finite_skill_returns_to_stand(self):
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        self.assertEqual(
            go2.set_mode("heart").message, "FixStand started; target mode heart will start after transition"
        )
        go2.advance(0.2)
        self.assertEqual(modes(go2), ('stand', 'FixStand before heart'))
        go2.advance(1.0)
        self.assertEqual(modes(go2), ('heart', ''))
        self.assertEqual(
            go2.set_mode("crouch").message, "finishing motion before crouch", "heart queues the next request"
        )
        go2.advance(3.0)
        self.assertEqual(modes(go2), ('crouch', 'skill recovery complete'))

    def test_dance_plays_its_22_s_and_queues_the_next_request(self):
        """Dance plays for 22 seconds before the queued request starts."""
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        self.assertEqual(
            go2.set_mode("dance").message, "FixStand started; target mode dance will start after transition"
        )
        go2.advance(1.2)
        self.assertEqual(modes(go2), ('dance', ''))
        self.assertEqual(phase_of('dance', False, ''), 'running')
        self.assertEqual(go2.set_mode('stand').message, 'finishing motion before stand')
        go2.advance(20.0)
        self.assertEqual(modes(go2), ('dance', 'finishing motion before stand'))
        go2.advance(2.0)
        self.assertEqual(go2.status().mode, 'stand')
        go2.set_mode("dance")
        go2.advance(1.4)  # 被动（遥控的正常休眠）也等它跳完
        self.assertEqual(go2.status().mode, 'dance')
        go2.set_mode("passive")
        go2.advance(5.0)
        self.assertEqual(go2.status().mode, 'dance')
        go2.set_mode("passive_direct")
        go2.advance(0.4)  # 只有急刹立刻生效
        self.assertNotEqual(go2.status().mode, 'dance')

    def test_flip_recovers_through_a_timed_walk(self):
        go2 = FakeGo2()
        go2.set_mode("backflip")
        go2.advance(1.2)
        self.assertEqual(go2.status().mode, 'backflip')
        go2.advance(1.8)
        self.assertEqual(modes(go2), ('stand', 'flip complete; FixStand before Walk'))
        go2.advance(1.0)
        self.assertEqual(modes(go2), ('walk', 'flip recovery; Walk for 2 s before FixStand'))
        go2.advance(2.0)
        self.assertEqual(modes(go2), ('stand', 'exit gait complete; FixStand'))

    def test_holding_skills_and_their_exits(self):
        go2 = FakeGo2()
        go2.set_mode("wave")
        go2.advance(1.2)
        go2.advance(30)
        self.assertEqual(modes(go2), ('wave', ''), 'the wave keeps waving')
        self.assertEqual(go2.set_mode('stand').message, 'lowering wave paw before recovery')
        go2.advance(0.2)
        self.assertEqual(go2.status().mode, 'wave')
        go2.advance(0.4)
        self.assertEqual(modes(go2), ('stand', ''))
        go2.set_mode("sit")
        go2.advance(1.2)
        self.assertEqual(go2.set_mode('ai_agent').message, 'sit recovery before walk')
        go2.advance(3.8)
        self.assertEqual(modes(go2), ('stand', 'skill recovery complete; FixStand before walk'))
        go2.advance(1.0)
        self.assertEqual((go2.status().mode, go2.status().ai_agent_enabled), ('walk', True))

    def test_upright_exit_drops_the_queued_target(self):
        go2 = FakeGo2()
        go2.set_mode("handstand")
        go2.advance(1.2)
        self.assertEqual(go2.set_mode('ai_agent').message, 'BackStandEnd before FreeWalk')
        go2.advance(0.8)
        self.assertEqual(go2.status().mode, 'free_walk')
        go2.advance(2.2)
        status = go2.status()
        self.assertEqual((status.mode, status.reason, status.ai_agent_enabled),
                         ('stand', 'upright recovery complete; FixStand', True), 'parked in stand, flag still set')

    def test_stand_during_a_fixstand_leaves_a_stale_reason(self):
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        go2.set_mode("wave")
        go2.advance(0.2)
        self.assertEqual(go2.set_mode('stand').message, 'already in requested mode')
        go2.advance(3.0)
        self.assertEqual(
            modes(go2), ("stand", "FixStand before wave"), "the controller only rewrites reason on transitions"
        )

    def test_velocity_reaches_walk_only_through_the_selected_input(self):
        go2 = FakeGo2()
        go2.set_mode('ai_agent')
        go2.send_velocity('ai_agent', .2, 0, 0)
        self.assertIsNone(go2.last_velocity, 'no velocity during FixStand')
        go2.advance(1.01)
        go2.send_velocity('navigation', .2, 0, 0)
        self.assertIsNone(go2.last_velocity, '/cmd_vel is not forwarded in ai_agent')
        go2.send_velocity('ai_agent', .2, 0, .1)
        self.assertEqual(go2.last_velocity[1:], (.2, 0, .1))
        go2.set_mode('walk')
        go2.send_velocity('ai_agent', .3, 0, 0)
        self.assertIsNone(go2.last_velocity, 'remote walk: /cmd_vel_ai is dropped and the cache zeroed')

    def test_fault_crouches_then_passive(self):
        go2 = FakeGo2()
        go2.set_mode("ai_agent")
        go2.advance(1.2)
        go2.fault('motor 4 feedback invalid')
        go2.advance(0.2)
        self.assertEqual((go2.status().protective_crouch, go2.status().reason), (True, 'motor 4 feedback invalid'))
        go2.advance(1.0)
        self.assertEqual((go2.status().mode, go2.status().ai_agent_enabled), ('passive', False))


if __name__ == '__main__':
    unittest.main()
