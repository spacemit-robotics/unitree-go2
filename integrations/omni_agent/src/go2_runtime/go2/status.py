"""Snapshot of the go2 node's `/go2/status` (std_msgs/String carrying JSON) as plain data.

Source: unitree-go2, node.cpp `Node::publish_status`.  The node publishes
every 200 ms (5 Hz, no on-change publishing) with RELIABLE + TRANSIENT_LOCAL depth 1:

    {"robot", "ros_domain_id", "board_profile", "backend", "mode", "protective_crouch",
     "reason", "navigation_enabled", "ai_agent_enabled", "calibration_active", "imu_valid",
     "imu_age_ms", "joints": [{"name", "valid", "position_anchored", "feedback_age_ms"}],
     "leg_errors": [str x 4]}

Neither a mode nor control_source alone identifies the AI input.
`mode` is the controller mode (see AI_GAITS for the shared policies);
`ai_agent_enabled` / `navigation_enabled` say which input the node forwards and follow
the last *accepted* set_mode request string (any other accepted request clears both;
entering passive clears both).  `reason` is the controller's raw English reason; it is
sticky (only rewritten on transitions), so it is read as a hint, never as live health.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import re

# Controller mode names (controller.cpp mode_name).  The AI gait depends on the controller version.
FINITE_MODES = ('heart', 'dance', 'forward_jump', 'right_flip', 'forward_flip', 'backflip')
HOLDING_MODES = ('sit', 'wave', 'handstand', 'leggedstand', 'rollover')
GAIT_MODES = ('walk', 'run', 'terrain', 'free_walk', 'free_bound', 'b_v2_stand', 'supermimic_rough')
FLIP_MODES = ('right_flip', 'forward_flip', 'backflip')
# Finite skills the controller plays to the end whatever is requested meanwhile (the request is queued, "finishing
# motion before X") and that last too long for the rest to pass as a transition: heart 16.8 s, dance 22 s.  The
# jump is queued behind in the same way but is over within 2.4 s.
LONG_FINITE_MODES = ('heart', 'dance')
# Once the go2 is in one of these, nothing we can send stops it sooner: a flip must not be interrupted in the air,
# the heart and the dance are played to the end.  A cancel is answered not_interruptible (actions/skills.py).
UNINTERRUPTIBLE_MODES = FLIP_MODES + LONG_FINITE_MODES
UPRIGHT_MODES = ('handstand', 'leggedstand')   # their exit runs free_walk for 2 s, then FixStand
WALK_REQUESTS = ('walk', 'navigation', 'follow', 'ai_agent')
# Manual walking, navigation and AI share walk. Keep accepting older controllers' AI gaits.
# A matching gait alone never establishes ownership. Check both input flags.
AI_GAITS = ('walk', 'free_walk', 'b_v2_stand', 'supermimic_rough')
AI_REQUESTS = ('ai_agent', 'navigation')

# Reasons the controller sets when a transition toward a named mode is queued
# (controller.cpp set_mode / finish_skill).  The captured group is the target mode.
_PENDING = re.compile(r'^(?:FixStand|skill recovery complete; FixStand|sit recovery|finishing motion|lowering wave) '
                      r'before ([a-z0-9_]+)$')


def target_of(request):
    """Controller mode a set_mode request string ends up in."""
    return 'walk' if request in WALK_REQUESTS else request


def targets_of(request):
    """Every controller mode a set_mode request may end up in on the go2 builds we run against."""
    return AI_GAITS if request in AI_REQUESTS else (target_of(request),)


def pending_target(reason):
    """The mode a queued transition is heading to, from the controller reason; None when none is named."""
    match = _PENDING.match(reason or '')
    return match.group(1) if match else None


def transitional(reason):
    """True while the reason says a transition or exit is still under way.

    Every queued/exit reason in controller.cpp contains " before " (FixStand before X,
    sit recovery before X, finishing motion before X, lowering wave paw before recovery,
    BackStandEnd before FreeWalk, flip complete; FixStand before Walk, FreeWalk for 2 s
    before FixStand, finishing recovery before crouch and passive); entry gates start with
    "waiting for " (LeggedStand entry pose/body settle, flip ready pose, motor feedback).
    """
    reason = reason or ''
    return ' before ' in reason or reason.startswith('waiting for ')


def phase_of(mode, protective, reason):
    """Coarse phase in the old skill_phase vocabulary, derived from mode + reason.

    recovering: protective crouch; running: a queued transition/exit or a finite skill;
    holding: a held skill pose; idle: a settled pose or gait that takes the next request.
    """
    if protective:
        return 'recovering'
    if transitional(reason) or mode in FINITE_MODES:
        return 'running'
    if mode in HOLDING_MODES:
        return 'holding'
    return 'idle'


def _bool(fields, key):
    value = fields[key]
    if not isinstance(value, bool):
        raise ValueError(key)
    return value


def _text(fields, key, default=None):
    value = fields.get(key, default) if default is not None else fields[key]
    if not isinstance(value, str):
        raise ValueError(key)
    return value


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('number')
    return float(value)


@dataclass(frozen=True)
class Joint:
    name: str
    valid: bool
    anchored: bool
    age_ms: float


@dataclass(frozen=True)
class Go2Status:
    robot: str
    ros_domain_id: int
    mode: str
    protective_crouch: bool
    reason: str
    navigation_enabled: bool
    ai_agent_enabled: bool
    calibration_active: bool
    imu_valid: bool
    imu_age_ms: float
    joints: tuple            # Joint per motor, node order FR, FL, RR, RL x (hip, thigh, calf)
    leg_errors: tuple        # one string per leg, '' when healthy
    received_at: float       # monotonic seconds when this runtime received the message
    board_profile: str = ''
    backend: str = ''
    follow_ready: bool = False
    follow_busy: bool = False
    follow_agent: bool = False
    follow_ticket: int = 0
    follow_start_ns: int = 0

    @classmethod
    def from_json(cls, text, received_at):
        """Parse the `data` of one /go2/status message; anything malformed raises ValueError."""
        try:
            fields = json.loads(text)
        except (TypeError, ValueError) as exc:
            raise ValueError('malformed_go2_status') from exc
        return cls.from_fields(fields, received_at)

    @classmethod
    def from_fields(cls, fields, received_at):
        try:
            if not isinstance(fields, dict):
                raise ValueError('not_an_object')
            domain = fields['ros_domain_id']
            if isinstance(domain, bool) or not isinstance(domain, int) or domain < 0:
                raise ValueError('ros_domain_id')
            joints = fields['joints']
            legs = fields['leg_errors']
            if not isinstance(joints, list) or not isinstance(legs, list) or not all(isinstance(e, str) for e in legs):
                raise ValueError('joints')
            parsed = tuple(Joint(_text(j, 'name'), _bool(j, 'valid'), _bool(j, 'position_anchored'),
                                 _number(j.get('feedback_age_ms', -1.0))) for j in joints)
            mode = _text(fields, 'mode')
            if not mode:
                raise ValueError('mode')
            ticket = fields.get("person_follow_ticket", 0)
            start = fields.get("person_follow_start_ns", 0)
            if any(type(value) is not int or not 0 <= value < 2**63 for value in (ticket, start)):
                raise ValueError("invalid follow session")
            return cls(robot=_text(fields, 'robot'), ros_domain_id=domain, mode=mode,
                       protective_crouch=_bool(fields, 'protective_crouch'), reason=_text(fields, 'reason'),
                       navigation_enabled=_bool(fields, 'navigation_enabled'),
                       ai_agent_enabled=_bool(fields, 'ai_agent_enabled'),
                       calibration_active=_bool(fields, 'calibration_active'), imu_valid=_bool(fields, 'imu_valid'),
                       imu_age_ms=_number(fields.get('imu_age_ms', -1.0)), joints=parsed, leg_errors=tuple(legs),
                       received_at=float(received_at), board_profile=_text(fields, 'board_profile', ''),
                       backend=_text(fields, 'backend', ''),
                       follow_ready=fields.get("person_follow_ready") is True,
                       follow_busy=fields.get("person_follow_navigation_busy") is True,
                       follow_agent=fields.get("person_follow_agent") is True,
                       follow_ticket=ticket, follow_start_ns=start)
        except (KeyError, TypeError, AttributeError, ValueError) as exc:
            raise ValueError('malformed_go2_status') from exc

    # ---- derived ----
    @property
    def protective(self):
        return self.protective_crouch

    @property
    def leg_faults(self):
        return tuple(e for e in self.leg_errors if e)

    @property
    def joints_ok(self):
        """All twelve motors report valid, session-anchored feedback."""
        return len(self.joints) == 12 and all(j.valid and j.anchored for j in self.joints)

    def age(self, now):
        return now - self.received_at

    def as_dict(self, reason=None):
        """Diagnostics for /v1/status (joints summarised); `reason` overrides a known-stale controller reason."""
        live = self.reason if reason is None else reason
        ages = [j.age_ms for j in self.joints if j.valid]
        return dict(robot=self.robot, ros_domain_id=self.ros_domain_id, board_profile=self.board_profile,
                    backend=self.backend, mode=self.mode, protective_crouch=self.protective_crouch,
                    reason=self.reason, navigation_enabled=self.navigation_enabled,
                    ai_agent_enabled=self.ai_agent_enabled, calibration_active=self.calibration_active,
                    imu_valid=self.imu_valid, imu_age_ms=self.imu_age_ms,
                    joints_valid=sum(1 for j in self.joints if j.valid and j.anchored), joints_total=len(self.joints),
                    joint_feedback_max_age_ms=max(ages) if ages else None, leg_errors=list(self.leg_errors),
                    phase=phase_of(self.mode, self.protective_crouch, live), pending_target=pending_target(live))
