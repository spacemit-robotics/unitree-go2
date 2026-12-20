"""Who may drive, derived from /go2/status and never assumed.

The JSON /go2/status has no epoch, requested mode or
velocity source, so ownership is reconstructed from what it does carry: `mode`,
`ai_agent_enabled`, `navigation_enabled`, `protective_crouch` and the controller `reason`.

Session start (handover).  The operator hands the robot over by selecting ai_agent (SBUS
slot 6, the web button, or `ros2 service call ... ai_agent`).  When a snapshot shows
ai_agent_enabled, navigation not enabled, no protective crouch and a mode other than passive,
a session starts: `session` += 1 and we expect the consequences of an `ai_agent` request.

While owned, every accepted set_mode of ours replaces the expectation (`requested()`): the
request string, its controller target (ai_agent -> one of status.AI_GAITS), whether it leaves ai_agent_enabled
set (only `ai_agent` does; the node clears the flag on every other accepted request, our own
skills included), the mode at request time (origin) and when we sent it.  Each new snapshot
must stay consistent with the expectation; the first inconsistency is a foreign transition
(remote, web, CLI, fault) that ends the session (`session` += 1, not owned):

  1. protective_crouch                    (fault crouch, or someone requested passive/passive_direct)
  2. mode == passive
  3. navigation_enabled                   (we never request navigation)
  4. ai_agent_enabled != expected flag    (flag dropped: someone requested another mode;
                                           flag raised while we run a skill: ai_agent re-selected)
  5. the reason names a queued target that is not ours ("FixStand before X", "sit recovery
     before X", "finishing motion before X", "skill recovery complete; FixStand before X")
  6. mode outside {target, stand, origin until first left, free_walk after a handstand /
     leggedstand origin, walk around a flip}   (stand covers FixStand, recoveries and the
     controller's own stale-feedback hold that drops walk to stand)

A foreign transition that itself satisfies the handover test (the operator re-selected
ai_agent) starts the next session in the same step, so the brain sees one epoch change.

Known gaps, inherent to a status without sequence numbers: a foreign request that changes
nothing observable (same request string, same mode) is invisible, and a foreign request
landing at the same instant as ours and overridden by it cannot be told apart.

Snapshots that were already in flight when our request was answered may still show the
previous state; for GRACE_S after a request a snapshot consistent with the previous
expectation is ignored rather than counted as foreign.

A request sent without a reply (set_mode timed out, `unconfirmed`) may still be carried out
at any later time; an action ending is no evidence that it will not be.  The node serves
/go2/set_mode in one mutually exclusive callback group (unitree_go2 node.cpp), so our
requests are handled in the order sent.  Unanswered ones therefore stay chained through
`previous` down to the last settled expectation, and a snapshot any of them explains is
ours.  One of them is settled when the go2 is seen carrying it out (it explains the
snapshot and nothing older does, or the go2 has left the older one's target for its own):
everything older is then settled too, and the next one is expected to start from where the
go2 now is.  A reply to a later request settles every earlier one at once (`catching_up`):
they were handled first, and their states are still accepted until the go2 follows it.

The controller only rewrites `reason` on transitions, so a request it answers "already in
requested mode" (for instance stand during a FixStand toward a skill, which only drops the
queued target) leaves a stale "... before X" reason behind; `reason()` hides it until the
mode changes.
"""
from __future__ import annotations

import logging
from dataclasses import dataclass, replace
from typing import Optional

from ..go2.status import AI_GAITS, FLIP_MODES, UPRIGHT_MODES, pending_target, phase_of, target_of, targets_of

log = logging.getLogger(__name__)

DEFAULT_MAX_STATUS_AGE_S = 0.8   # /go2/status is 5 Hz without on-change publishing: four periods
# A serial timeout can clear on the next successful transaction. Require consecutive leg
# errors at 5 Hz to filter a transient, adding one status period to persistent fault detection.
# Invalid joint feedback and a protective crouch still block immediately.
LEG_FAULT_STATUSES = 2
GRACE_S = 0.25                   # one status period plus delivery jitter
NOT_OWNED = 'not_owned_operator_must_switch_remote_to_ai_agent'
ALREADY = 'already in requested mode'


@dataclass(frozen=True)
class Expectation:
    request: str                 # set_mode string ('ai_agent', 'wave', 'stand', ...)
    target: str                  # controller mode it leads to
    ai: bool                     # ai_agent_enabled after it
    origin: str                  # controller mode when it was sent
    at: float                    # when it was answered (monotonic)
    left_origin: bool = False    # a later snapshot showed a mode other than origin
    frozen_mode: Optional[str] = None   # answered "already in requested mode": reason is stale while in this mode
    previous: Optional['Expectation'] = None
    operator: bool = False       # adopted from the operator's handover, not sent by us
    unconfirmed: bool = False    # sent without a reply and not followed yet: the node may still carry it out
    catching_up: bool = False    # answered while earlier requests were unanswered: they may still show until this does

    @property
    def pending(self):
        """The expectations chained in `previous` still hold until the go2 follows this one."""
        return self.unconfirmed or self.catching_up

    @property
    def targets(self):
        """Possible controller modes, including all supported AI gaits."""
        return targets_of(self.request)

    def allowed_modes(self):
        allowed = {*self.targets, 'stand'}
        if not self.left_origin:
            allowed.add(self.origin)
        if self.origin in UPRIGHT_MODES:
            allowed.add('free_walk')
        if self.target in FLIP_MODES or self.origin in FLIP_MODES:
            allowed.add('walk')   # flip recovery: FixStand, walk 2 s, FixStand
        return allowed

    def violation(self, status):
        """Why `status` cannot follow from this expectation; None when it can."""
        if status.protective_crouch:
            return 'protective_crouch'
        if status.mode == 'passive':
            return 'passive'
        if status.navigation_enabled:
            return 'navigation_selected'
        if status.ai_agent_enabled != self.ai:
            return 'ai_agent_released' if self.ai else 'ai_agent_reselected'
        if not (self.frozen_mode is not None and status.mode == self.frozen_mode):
            queued = pending_target(status.reason)
            if queued is not None and queued not in self.targets:
                return 'foreign_target_' + queued
        if status.mode not in self.allowed_modes():
            return 'foreign_mode_' + status.mode
        return None


def followed(expectation, older, status):
    """`status`, which `expectation` explains, shows the node has handled it: nothing older explains the status, or
    the go2 has left the settled older expectation's target for this one's (every expectation allows stand, so stand
    after a gesture is told apart only this way)."""
    if not any(o.violation(status) is None for o in older):
        return True
    o = older[0]
    return not o.unconfirmed and status.mode in expectation.targets and status.mode not in o.targets


def chained(expectations):
    """Link a newest-first list back into one expectation through `previous`."""
    head = None
    for e in reversed(expectations):
        head = replace(e, previous=head)
    return head


def handover(status):
    """The operator's ai_agent selection is in force."""
    return (status is not None and status.ai_agent_enabled and not status.navigation_enabled
            and not status.protective_crouch and status.mode != 'passive')


class Ownership:
    def __init__(self, max_status_age_s=DEFAULT_MAX_STATUS_AGE_S, expected_domain=None, expected_robot=None,
                 local_domain=None):
        self.max_status_age_s = float(max_status_age_s)
        self.expected_domain, self.expected_robot, self.local_domain = expected_domain, expected_robot, local_domain
        self.session = 0
        self.owned = False
        self.expectation = None
        self.foreign_transitions = 0
        self.last_foreign = None     # {'rule', 'mode', 'at'} of the last foreign transition
        self._last = None            # last snapshot digested (identity)
        self._leg = (None, 0)        # (received_at of the newest status counted, statuses in a row with a leg error)
        self._late = None            # an unconfirmed request the go2 has just followed (take_late)

    # ---- our own requests ----
    def requested(self, request, status_before, now, reply_message='', unconfirmed=False):
        """Call right after the go2 node accepted our set_mode(request), or sent it without a reply (unconfirmed)."""
        if not self.owned:
            return
        e = self.expectation
        if unconfirmed and e is not None and e.request == request:
            return   # the same request once more leads nowhere the expected one does not
        origin = status_before.mode if status_before is not None else (
            self.expectation.origin if self.expectation else 'stand')
        target = target_of(request)
        frozen = None
        if reply_message == ALREADY:
            # "already in requested mode": the node stays where it is, which for ai_agent may be free_walk.
            before = status_before.mode if status_before is not None else None
            frozen = before if before in targets_of(request) else target
        if e is None or not e.pending:
            previous = None if e is None else replace(e, previous=None)
        elif unconfirmed:
            previous = e   # queued behind the unanswered ones
        else:
            previous = chained([replace(x, unconfirmed=False) for x in self._chain(e)])   # handled before this one
        self.expectation = Expectation(request, target, request == 'ai_agent', origin, float(now),
                                       frozen_mode=frozen, previous=previous, unconfirmed=unconfirmed,
                                       catching_up=not unconfirmed and e is not None and e.pending)

    @staticmethod
    def _chain(e):
        found = [e]
        while found[-1].previous is not None:
            found.append(found[-1].previous)
        return found

    def unanswered(self):
        """Requests of ours the node may still carry out (sent without a reply, not followed yet), newest first."""
        found, e = [], self.expectation if self.owned else None
        while e is not None and e.unconfirmed:
            found.append(e.request)
            e = e.previous
        return found

    def unresolved(self, request=None):
        """Some request of ours (or that `request`) went out without a reply and the go2 has not followed it yet."""
        found = self.unanswered()
        return bool(found) if request is None else request in found

    def take_late(self):
        """The unconfirmed request the go2 has just followed, once; None otherwise."""
        late, self._late = self._late, None
        return late

    # ---- snapshots ----
    def _possible(self, expectation, status):
        """Include snapshots that may still show a prior or unanswered mode request."""
        if expectation.pending:
            return self._chain(expectation)
        if expectation.previous and status.received_at - expectation.at <= GRACE_S:
            return [expectation, expectation.previous]
        return [expectation]

    def update(self, status):
        """Digest a snapshot once; returns True when a foreign transition ended the session."""
        if status is None or status is self._last:
            return False
        self._last = status
        mismatch = self.identity_blockers(status)
        if mismatch:
            if self.owned:
                self._drop(status, mismatch[0])
                return True
            return False
        if not self.owned:
            if handover(status):
                self._start(status)
            return False
        expectation = self.expectation
        problem = expectation.violation(status)
        in_grace = 0 <= status.received_at - expectation.at <= GRACE_S
        chain = self._possible(expectation, status)
        if problem is None:
            if expectation.pending and followed(expectation, chain[1:], status):
                if expectation.unconfirmed:
                    self._late = expectation.request   # the node took it after all
                expectation = replace(expectation, unconfirmed=False, catching_up=False,
                                      previous=replace(chain[1], previous=None, unconfirmed=False, catching_up=False)
                                      if len(chain) > 1 else None)
                self.expectation = expectation
            if not in_grace:
                left = expectation.left_origin or status.mode != expectation.origin
                frozen = expectation.frozen_mode if status.mode == expectation.frozen_mode else None
                if left != expectation.left_origin or frozen != expectation.frozen_mode:
                    self.expectation = replace(expectation, left_origin=left, frozen_mode=frozen)
            return False
        k = next((i for i, x in enumerate(chain) if i and x.violation(status) is None), None)
        if k is not None and expectation.pending:
            # An earlier request of ours (or the settled one before them) explains it; once the go2 is seen carrying
            # it out, everything older is settled and the next one starts from here.
            if followed(chain[k], chain[k + 1:], status):
                self.expectation = chained(chain[:k - 1] + [
                    replace(chain[k - 1], origin=status.mode, left_origin=False),
                    replace(chain[k], unconfirmed=False, catching_up=False)])
            return False
        if k is not None and in_grace:
            return False   # sampled before our request was handled
        self._drop(status, problem)
        if handover(status):
            self._start(status, bump=False)
        return True

    def _drop(self, status, problem):
        self.session += 1
        self.foreign_transitions += 1
        self.last_foreign = dict(rule=problem, mode=status.mode, at=status.received_at)
        self.owned, self.expectation = False, None
        self._late = None

    def _start(self, status, bump=True):
        if bump:
            self.session += 1
        self.owned = True
        self.expectation = Expectation('ai_agent', 'walk', True, status.mode, status.received_at, operator=True)

    # ---- derived views ----
    def reason(self, status):
        """The controller reason, or '' while our own no-op request left a stale one behind."""
        e = self.expectation
        if status is None:
            return ''
        if self.owned and e is not None and e.frozen_mode is not None and status.mode == e.frozen_mode:
            return ''
        return status.reason

    def phase(self, status):
        return None if status is None else phase_of(status.mode, status.protective_crouch, self.reason(status))

    def drives(self, status):
        """Velocity on /cmd_vel_ai reaches the walk policy: our last request is ai_agent, the node
        forwards it (ai_agent_enabled) and the controller is in its AI gait (status.AI_GAITS) with no transition
        queued."""
        return bool(self.owned and self.expectation is not None and self.expectation.ai and status is not None
                    and not self.identity_blockers(status) and not status.calibration_active
                    and status.ai_agent_enabled and not status.navigation_enabled
                    and status.mode in AI_GAITS and self.phase(status) == 'idle')

    def mode_blocker(self, status, now):
        """Read-only last check before set_mode. Only the body tick may consume a takeover."""
        expected = self.expectation
        if not self.owned or expected is None:
            return "not_owned"
        if not self.fresh(status, now):
            return "go2_status_stale"
        mismatch = self.identity_blockers(status)
        if mismatch:
            return mismatch[0]
        if status.calibration_active:
            return "go2_calibration_active"
        problem = expected.violation(status)
        if problem is None or any(e.violation(status) is None for e in self._possible(expected, status)[1:]):
            return None
        return problem

    def fresh(self, status, now):
        return status is not None and 0 <= status.age(now) <= self.max_status_age_s

    def identity_blockers(self, status):
        found = []
        if self.expected_domain is not None and (
                (self.local_domain is not None and self.local_domain != self.expected_domain)
                or (status is not None and status.ros_domain_id != self.expected_domain)):
            found.append('ros_domain_mismatch')
        if self.expected_robot and status is not None and status.robot != self.expected_robot:
            found.append('go2_robot_mismatch')
        return found

    def leg_fault(self, status):
        """True when the newest LEG_FAULT_STATUSES statuses all report a leg error.

        Counted per status message (by its receive time), whoever asks first: the tick and the lock-free
        state() both come here, and both compute the same pair from the one stored before.
        """
        at, run = self._leg
        if at is None or status.received_at > at:
            run = run + 1 if status.leg_faults else 0
            self._leg = (status.received_at, run)
            if run == LEG_FAULT_STATUSES:
                log.warning('go2 连续 %d 次状态都报腿通信异常，按故障拦：%s', run, '；'.join(status.leg_faults))
        return run >= LEG_FAULT_STATUSES

    def blockers(self, status, now):
        """Why no mode request or velocity may go out now, root cause first; empty means go."""
        found = self.identity_blockers(status)
        if status is None:
            return found + ['go2_status_missing']
        if not self.fresh(status, now):
            found.append('go2_status_stale')
        if status.calibration_active:
            found.append('go2_calibration_active')
        if status.protective_crouch:
            found.append('protective_crouch')
        if not status.imu_valid:
            found.append('go2_imu_invalid')
        if self.leg_fault(status):
            found.append('go2_leg_error')
        if not status.joints_ok:
            found.append('go2_joint_feedback_invalid')
        if not self.owned:
            found.append(NOT_OWNED)
        return found

    def velocity_blockers(self, status, now):
        """Blockers for velocity-driven actions; a transition or finite skill must finish first."""
        found = self.blockers(status, now)
        phase = self.phase(status)
        if phase in ('running', 'recovering') and 'protective_crouch' not in found:
            found.append('skill_' + phase)
        return found

    def state(self):
        e = self.expectation
        return dict(session=self.session, owned=self.owned, handed_over=self.owned,
                    requested=None if e is None else e.request, target_mode=None if e is None else e.target,
                    expects_ai_agent=None if e is None else e.ai, origin_mode=None if e is None else e.origin,
                    by_operator=None if e is None else e.operator,
                    foreign_transitions=self.foreign_transitions, last_foreign=self.last_foreign,
                    max_status_age_s=self.max_status_age_s, expected_ros_domain_id=self.expected_domain,
                    local_ros_domain_id=self.local_domain, expected_robot=self.expected_robot)
