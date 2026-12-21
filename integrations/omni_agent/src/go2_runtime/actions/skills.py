"""One action runner per skill: request the mode, watch /go2/status, report done or why not.

The catalog covers postures, gestures, jumps, upright stands and flips.
Skill names follow the controller labels in node.cpp:
`handstand` is 直立 (up on the hind legs), `leggedstand` is 倒立.

Not skills, and not here:
  gaits (walk, run, terrain, free_walk, free_bound, b_v2_stand, perceptive, supermimic) need a velocity stream, and
      the node forwards /cmd_vel_ai only after an `ai_agent` request (node.cpp), which runs the build's AI
      gait (status.AI_GAITS);
  rollover is the fall recovery: the controller accepts it only with the body tilted past 60 deg
      (controller.cpp set_mode).  Getting a fallen dog back up is the operator's call, on the remote (H low 0.5 s);
      whether the brain would still own a dog that has fallen has not been looked at.

/go2/status carries no skill phase or requested mode, so completion is inferred from `mode` and the
controller `reason` (unitree-go2 controller.cpp), and only from snapshots received after our set_mode
was accepted:

  pose    (stand, crouch): mode == target with no transition queued in the reason, held for
          POSE_SETTLE_S, and the body stopped (joint and yaw feedback).
  holding (sit): the skill mode itself must be seen; success once it has been held with no
          transition queued for the skill's settle_s.  Leaving the mode afterwards fails the action.
  gesture (wave, handstand, leggedstand): the skill mode must be seen; after hold_s the runner asks for stand
          itself and the action succeeds once stand has settled.  The go2 keeps waving / balancing until the
          next request, and body/1 succeeded means everything the action started has halted, so these are made
          finite here.  The upright stands come down through their own exit (lowering, FreeWalk 2 s, FixStand).
  finite  (forward_jump, heart, dance, the flips): the skill mode must be seen at least once (each lasts well over one
          200 ms status period); after the controller leaves it, success once it is back in stand with no
          transition queued, held for POSE_SETTLE_S, body stopped.  The jump returns to stand ("skill recovery
          complete"); flips go stand -> walk 2 s -> stand ("exit gait complete; FixStand").

Anything else ends the action as failed, never as succeeded: stale status, protective crouch,
lost ownership (any foreign transition, see safety/ownership.py), or the skill's max_duration_s.

Risk (body/1 risk_class; the brain's 限权 table, omni-agent ADR-0004): the jump is elevated, so the slow brain
asks for a spoken confirmation first and the fast brain never does it; the upright stands and the flips are high,
which body.py lets through only while the operator has armed them (listed as unavailable, with that reason,
otherwise).  A deployment can switch single skills off with a
reason (config `skills_off`): the heart on a go2 build that refuses it, flips on a dog that carries a camera.

A flip in the air is never interrupted from here: the controller enters any other requested mode at once, without
waiting for the landing (controller.cpp set_mode has an exit for the jump, sit, wave and the upright stands, none
for the flips), so safety/output.py refuses to send a mode while the go2 reports a flip; the flip lands and the
controller walks it back to stand on its own.  Read from the controller source, not yet tried on a dog.

The jump, the heart and the dance are the opposite case: the controller plays them to the end whatever is requested
meanwhile and queues the request ("finishing motion before X"; only the remote's passive_direct cuts in).  For the
jump that is its last second or two, a transition like any other exit, and a cancel ends with halted true.  The
heart and the dance go on for up to 17 s and 22 s (LONG_FINITE_MODES).

During UNINTERRUPTIBLE_MODES, cancel returns not_interruptible with the remaining time bound.
The action continues to its own result. A stop still latches and requests stand, but the controller
may queue the request. The receipt reports whether motion actually stopped.
"""
from __future__ import annotations

from dataclasses import dataclass

from ..errors import NotInterruptible, RuntimeRejected
from ..go2.status import LONG_FINITE_MODES, UNINTERRUPTIBLE_MODES, transitional
from ..safety import readiness

POSE, HOLDING, GESTURE, FINITE = 'pose', 'holding', 'gesture', 'finite'
NORMAL, ELEVATED, HIGH = 'normal', 'elevated', 'high'
# Held controller modes in which the body keeps moving (the paw waves, the upright stands balance) until another
# mode is requested.
KEEPS_MOVING = ('wave', 'handstand', 'leggedstand')
# How long the paw waves before the runner stands the dog back up (to be tuned on the dog).
WAVE_HOLD_S = 3.0
# How long an upright stand is held before the runner brings the dog down (not yet tried on a dog).
UPRIGHT_HOLD_S = 5.0
# go2.yaml stand_duration_sec / crouch_pose_duration_sec are 1.0 s: the pose interpolation is
# over by then, and the body-stopped test confirms it.
POSE_SETTLE_S = 1.2
# The posture a controller mode puts the body in, for the posture effects (contracts/body 效果核验).
POSTURES = {'stand': 'standing', 'walk': 'standing', 'free_walk': 'standing', 'b_v2_stand': 'standing',
            'supermimic_rough': 'standing',
            'wave': 'standing', 'sit': 'sitting', 'crouch': 'lying'}
# The body's posture right now, for the core state (contracts/body 状态 `posture`).  Wider than POSTURES: every gait is
# standing, and passive (motors limp, the dog rests on the ground) is lying.  Modes that are neither (flips, handstand,
# jump, ...) have no standard posture: None.
STATE_POSTURES = {**POSTURES, 'run': 'standing', 'terrain': 'standing', 'free_bound': 'standing', 'passive': 'lying'}


def posture_of(go2):
    """standing / sitting / lying, or None when the go2 status is missing or the mode has no standard posture."""
    if go2 is None:
        return None
    if go2.protective_crouch:
        return 'lying'
    return STATE_POSTURES.get(go2.mode)


@dataclass(frozen=True)
class Skill:
    capability_id: str
    standard_id: str | None  # the standard capability it implements (contracts/body 标准能力词表); None: the go2's own
    go2_mode: str
    completion: str          # pose: settled; holding: kept until the next request; gesture / finite: see above
    posture: str             # what the body looks like once done
    max_duration_s: float
    title: str
    description: str
    settle_s: float = 0.0    # holding skills: time after the mode is entered before reporting success
    hold_s: float = 0.0      # gestures: time in the mode before asking for stand
    requires_stopped: bool = True
    risk: str = NORMAL
    operator_checks: tuple = ()   # what the confirmation question asks the user to check
    resumable: bool = True   # safe to send again after an interruption: a posture is, another jump or flip is not
    runs_s: float = 0.0      # uninterruptible skills: longest time from entering the mode to standing settled

    @property
    def effect(self):
        if self.standard_id is None:
            return 'skill_completed'
        return 'posture_held' if self.standard_id.startswith('gesture.') else 'posture_reached'

    def describe(self):
        d = dict(capability_id=self.capability_id)
        if self.standard_id is not None:
            d['standard_id'] = self.standard_id
        d.update(version='1', kind='motion', title=self.title, description=self.description, risk_class=self.risk,
                 input_schema=dict(type='object', properties={}, additionalProperties=False),
                 expected_effects=[self.effect], resumable=self.resumable, max_duration_s=self.max_duration_s)
        if self.operator_checks:
            d['operator_checks'] = list(self.operator_checks)
        return d


# Durations follow unitree-go2: FixStand 1 s before every skill, sit exit up to 3.7 s, forward_jump 2.4 s, a flip
# under 3 s and then FixStand + 2 s walk + FixStand, an upright stand's exit 0.5 s lowering + 2 s FreeWalk + FixStand,
# Heart: 840 frames at 20 ms. Dance: 1100 frames at 20 ms. Include standing and settling in runs_s.
# Flips also need the controller's transitions through FixStand and walk.
SKILLS = (
    Skill('stand', 'posture.stand', 'stand', POSE, 'standing', 12.0, '站起来',
          '回到标准站姿；也用来结束坐下、招手', requires_stopped=False),
    Skill('sit', 'posture.sit', 'sit', HOLDING, 'sitting', 10.0, '坐下', '坐下并保持，直到下一条指令', settle_s=2.5),
    Skill('lie_down', 'posture.lie_down', 'crouch', POSE, 'lying', 12.0, '趴下', '四腿收拢趴到地面，电机仍上电'),
    Skill('wave', 'gesture.wave', 'wave', GESTURE, 'standing', 12.0, '招手', '抬起前腿挥几下，再放下站好',
          hold_s=WAVE_HOLD_S),
    Skill('forward_jump', None, 'forward_jump', FINITE, 'standing', 12.0, '向前跳',
          '向前跳一次，落地后回到站姿（用户说"跳一下""跳起来"）', risk=ELEVATED, resumable=False,
          operator_checks=('前方一米半没有人和东西',)),
    Skill('heart', None, 'heart', FINITE, 'standing', 30.0, '比心', '做一次比心动作（约 17 秒）后回到站姿',
          resumable=False, runs_s=20.0),
    Skill('dance', None, 'dance', FINITE, 'standing', 40.0, '跳舞',
          '原地跳一段舞（约 22 秒，开始后要跳完才停）再回到站姿（用户说"跳个舞""跳舞""来段舞蹈"）', resumable=False,
          runs_s=25.0),
    Skill('handstand', None, 'handstand', GESTURE, 'standing', 25.0, '直立',
          '后腿站立、前腿离地，保持几秒后放下回到站姿', hold_s=UPRIGHT_HOLD_S, risk=HIGH,
          operator_checks=('周围一米半没有人和东西',)),
    Skill('leggedstand', None, 'leggedstand', GESTURE, 'standing', 25.0, '倒立',
          '前腿撑地倒立，保持几秒后放下回到站姿', hold_s=UPRIGHT_HOLD_S, risk=HIGH,
          operator_checks=('周围一米半没有人和东西',)),
    Skill('backflip', None, 'backflip', FINITE, 'standing', 15.0, '后空翻', '后空翻一次，落地后回到站姿',
          risk=HIGH, resumable=False, operator_checks=('周围两米没有人和东西', '地面平整'), runs_s=10.0),
    Skill('forward_flip', None, 'forward_flip', FINITE, 'standing', 15.0, '前空翻', '前空翻一次，落地后回到站姿',
          risk=HIGH, resumable=False, operator_checks=('周围两米没有人和东西', '地面平整'), runs_s=10.0),
    Skill('right_flip', None, 'right_flip', FINITE, 'standing', 15.0, '右空翻', '向右侧空翻一次，落地后回到站姿',
          risk=HIGH, resumable=False, operator_checks=('周围两米没有人和东西', '地面平整'), runs_s=10.0),
)
SKILL_IDS = tuple(skill.capability_id for skill in SKILLS)


class SkillRunner:
    def __init__(self, skill, off=None):
        self.skill = skill
        self.capability_id, self.risk = skill.capability_id, skill.risk
        self.off = off   # why this deployment has it switched off (config `skills_off`); None: on

    def describe(self):
        return self.skill.describe()

    def unavailable_reason(self):
        return self.off

    # ---- ActionRunner ----
    def start(self, record, parameters, service):
        if parameters:
            raise RuntimeRejected('invalid_parameters')
        now, go2 = service.clock(), service.link.status()
        phase = service.ownership.phase(go2)
        if phase in ('running', 'recovering'):
            raise RuntimeRejected('skill_' + phase)
        if self.skill.requires_stopped and not readiness.stopped(service.telemetry.snapshot(now), now):
            raise RuntimeRejected('robot_still_moving')
        reply = service.request_mode(self.skill.go2_mode)
        if not reply.accepted and not reply.unknown:   # no reply is not a rejection: poll decides (E-8)
            raise RuntimeRejected(reply.message if reply.message in ('stop_latched', 'not_owned') else 'go2_rejected')
        service.update(record, state='executing', phase='requested', go2_mode=self.skill.go2_mode,
                       go2_reply=reply.message, requested_at=now, origin_mode=go2.mode, active_at=None,
                       settled_since=None, final_mode=None, final_phase=None)

    def cancel(self, record, reason, service):
        """Replace the skill with a stand request and end at once: the skill is no longer driven, the way a cleared
        planner goal is (body/1 halted).  Waiting for the stand to settle would outlast the brain's cancel limit
        (sit exits in up to 3.7 s) and turn every cancel into a stop.  A refused stand ends with halted false, so the
        brain escalates to stop; so does a stand the go2 has only queued behind a heart or a dance it entered between
        the last status and this request.

        Raises NotInterruptible, and changes nothing, while the go2 is in a flip, the heart or the dance: the action
        goes on to its own end (module docstring)."""
        if record['terminal']:
            return
        go2 = service.link.status()
        if (go2 is not None and not go2.protective_crouch and self.skill.go2_mode in UNINTERRUPTIBLE_MODES
                and go2.mode == self.skill.go2_mode):
            raise NotInterruptible(self._remaining_s(record, service.clock()),
                                   f'go2 要把{self.skill.title}做完，中途停不下来；要马上停只能用遥控')
        halted = True
        if go2 is not None and not go2.protective_crouch and not self._at_rest(service, go2):
            reply = service.request_mode('stand', safe=True)
            halted = reply.accepted and not self._plays_on(go2, reply)
        elif self._unanswered(service):
            halted = self._settle(service)
        service.update(record, halted=halted)
        self._finish(record, service, 'canceled', reason, go2)

    def _remaining_s(self, record, now):
        """The longest this action can still take: what is left of the skill's run counted from when its mode was
        first seen (now, if poll has not seen it yet), never more than what is left of max_duration_s."""
        entered = record.get('active_at') or now
        left = min(self.skill.runs_s - (now - entered), self.skill.max_duration_s - (now - record['requested_at']))
        return round(max(left, 1.0), 1)

    def _plays_on(self, go2, reply):
        """The go2 is playing this skill's long motion to its end and has only queued the stand behind it.  The reply
        says so itself; the snapshot covers a go2 build that words it differently."""
        return self.skill.go2_mode in LONG_FINITE_MODES and (
            go2.mode == self.skill.go2_mode or reply.message.startswith('finishing motion before '))

    @staticmethod
    def _at_rest(service, go2):
        """Nothing we asked for is still to come: a snapshot that shows our requests has the go2 passive, or standing
        with no transition queued.  FixStand before a skill is mode stand as well, and the skill follows unless a stand
        replaces it."""
        return service.shows_requests(go2) and (
            go2.mode == 'passive' or (go2.mode == 'stand' and not transitional(service.ownership.reason(go2))))

    def _unanswered(self, service):
        return service.ownership.unresolved(self.skill.go2_mode)

    @staticmethod
    def _settle(service):
        """Our start request went out without a reply and the go2 has not followed it: it may still be carried out
        whenever the node gets to it, so the action ending proves nothing.  The node serves set_mode in order, so a
        reply to a stand settles it as well (and stands the body up if it got through).  Returns halted."""
        return service.request_mode('stand', safe=True).accepted

    def abort(self, record, code, service, state='canceled'):
        """Stop, takeover or the runtime's own time limit: end now and send nothing; the stop's safe stop
        stands the body
        up, a takeover leaves it to the operator."""
        if not record['terminal']:
            if code == 'timeout' and self._unanswered(service):
                service.update(record, halted=self._settle(service))
            self._finish(record, service, state, code, service.link.status())

    def poll(self, record, service, now):
        go2 = service.link.status()
        if go2 is None or go2.age(now) > service.ownership.max_status_age_s:
            return self._finish(record, service, 'failed', 'go2_status_stale', go2)
        if go2.protective_crouch:
            return self._finish(record, service, 'failed', 'protective_crouch', go2)
        if not service.ownership.owned:
            # Any foreign transition, including the operator re-selecting ai_agent (new session).
            return self._finish(record, service, 'failed', 'ownership_lost', go2)
        if record['epoch'] != service.epoch:
            return self._finish(record, service, 'failed', 'epoch_changed', go2)
        returning = record['phase'] == 'returning'
        if service.ownership.expectation.request != ('stand' if returning else self.skill.go2_mode):
            return self._finish(record, service, 'failed', 'preempted', go2)
        if now - record['requested_at'] > self.skill.max_duration_s:
            if self._unanswered(service):
                service.update(record, halted=self._settle(service))
            return self._finish(record, service, 'failed', 'timeout', go2)
        if go2.received_at <= record['requested_at']:
            return   # sampled before our request; no evidence either way
        target = self.skill.go2_mode
        if self.skill.completion == POSE:
            if self._settled(record, service, go2, now, target, stopped=True):
                return self._finish(record, service, 'succeeded', 'completed', go2, final_phase='idle')
            if record['settled_since'] is not None and record['phase'] == 'requested':
                service.update(record, phase='settling')
            return
        if returning:
            if self._settled(record, service, go2, now, 'stand', stopped=True):
                return self._finish(record, service, 'succeeded', 'completed', go2, final_phase='idle')
            return
        if self.skill.completion == FINITE:
            return self._finite(record, service, go2, now)
        if record['phase'] == 'requested':
            if go2.mode != target:
                return
            service.update(record, phase='active', active_at=now)
        if go2.mode != target:
            return self._finish(record, service, 'failed', 'pose_lost', go2)
        if self.skill.completion == GESTURE:
            if now - record['active_at'] >= self.skill.hold_s:
                if not service.request_mode('stand').accepted:
                    # Still waving and nobody asked it to stop: halted is false and the brain escalates to stop
                    return self._finish(record, service, 'failed', 'return_rejected', go2)
                service.update(record, phase='returning', requested_at=now, settled_since=None)
            return
        if self._settled(record, service, go2, now, target, settle_s=self.skill.settle_s):
            return self._finish(record, service, 'succeeded', 'completed', go2, final_phase='holding')

    def _finite(self, record, service, go2, now):
        """A skill that ends by itself: seen running, then gone from the skill mode, then a settled stand.  The FixStand
        ahead of it is mode stand as well, so a stand before the skill mode was seen proves nothing."""
        target = self.skill.go2_mode
        if record['phase'] == 'requested':
            if go2.mode != target:
                return
            service.update(record, phase='active', active_at=now)
        if record['phase'] == 'active':
            if go2.mode == target:
                return
            service.update(record, phase='recovering', settled_since=None)
        if self._settled(record, service, go2, now, 'stand', stopped=True):
            return self._finish(record, service, 'succeeded', 'completed', go2, final_phase='idle')

    def _settled(self, record, service, go2, now, mode, settle_s=POSE_SETTLE_S, stopped=False):
        """`mode` held with no queued transition for settle_s (and the body still when asked); tracks the start."""
        steady = go2.mode == mode and not transitional(service.ownership.reason(go2))
        if steady and stopped:
            steady = readiness.stopped(service.telemetry.snapshot(now), now)
        if not steady:
            if record.get('settled_since') is not None:
                service.update(record, settled_since=None)
            return False
        if record.get('settled_since') is None:
            service.update(record, settled_since=now)
        return now - record['settled_since'] >= settle_s

    @staticmethod
    def _finish(record, service, state, code, go2, final_phase=None):
        service.update(record, state=state, code=code, finished_at=service.clock(),
                       final_mode=None if go2 is None else go2.mode,
                       final_phase=final_phase if final_phase is not None else service.ownership.phase(go2))


def skill_runners(skills=SKILLS, off=None):
    """`off`: capability_id -> why this deployment has that skill switched off (it stays listed, unavailable)."""
    off = off or {}
    return [SkillRunner(skill, off.get(skill.capability_id)) for skill in skills]
