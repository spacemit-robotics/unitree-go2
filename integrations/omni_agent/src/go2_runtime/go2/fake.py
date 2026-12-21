"""A go2 node stand-in for tests and desk demos.

It models the observable behaviour of the node and its controller:

- /go2/status is JSON sampled and published every 200 ms, not on change.  status() returns the
  last published snapshot, so a set_mode shows up only at the next publish, as on the robot.
- Input selection: an accepted request sets ai_agent_enabled / navigation_enabled to
  (request == 'ai_agent' / 'navigation') and clears them for every other request; entering
  passive clears both.  /cmd_vel_ai is forwarded only while ai_agent_enabled, /cmd_vel only
  while navigation_enabled, and only the walk mode consumes velocity.
- Controller: FixStand (mode stand, "FixStand before X") ahead of every policy mode, always
  restarted for wave/sit/forward_jump/heart/dance; sit, heart, dance and forward_jump queue the next request
  until their exit ends ("sit recovery before X", "finishing motion before X"); stand lowers
  the wave paw first; handstand/leggedstand exit through free_walk for 2 s and drop the queued
  target (they end in stand); flips recover through FixStand, walk 2 s, FixStand; finite skills
  return to stand ("skill recovery complete"); holding skills stay until the next request;
  rollover is refused unless the body is tilted; `passive` (graceful sleep) finishes a skill
  exit first, `passive_direct` (emergency brake) crouches at once; the protective crouch keeps
  mode stand with protective_crouch true for 1 s, then passive; requests during it are refused.

Durations are indicative: FixStand, crouch and protective crouch match go2.yaml (1 s); heart is
3 s here but 840 frames x 20 ms = 16.8 s on the robot. The dance
keeps the robot's length, 1100 frames x 20 ms = 22 s: it is the longest thing the controller plays to
the end whatever is requested meanwhile, and the tests want that at its real scale.  Drive time with
`advance()` in tests or `RealTimeTicker` in demos.
"""
from __future__ import annotations

import json
import threading
import time

from .link import ModeReply
from .status import (
    AI_REQUESTS,
    FLIP_MODES,
    GAIT_MODES,
    Go2Status,
    HOLDING_MODES,
    UPRIGHT_MODES,
    WALK_REQUESTS,
    target_of,
)

POSE_REQUESTS = ('passive', 'passive_direct', 'crouch', 'stand')
# Finite skills the controller plays to the end: a request during one is queued ("finishing motion before X").
PLAYED_OUT = ('heart', 'dance', 'forward_jump')
SKILL_MODES = PLAYED_OUT + FLIP_MODES + HOLDING_MODES
KNOWN = POSE_REQUESTS + WALK_REQUESTS + GAIT_MODES + SKILL_MODES
NEEDS_FIXSTAND = ('walk', 'free_walk', 'run', 'forward_jump', 'heart', 'dance', 'sit', 'terrain', 'free_bound',
                  'handstand', 'leggedstand', 'wave', 'right_flip', 'forward_flip', 'backflip', 'b_v2_stand',
                  'supermimic_rough')
FRESH_FIXSTAND = ('wave', 'sit') + PLAYED_OUT   # always start a new FixStand toward their entry pose
FIXSTAND_S, PROTECTIVE_S, ROLLOVER_S = 1.0, 1.0, 7.2
SKILL_S = {'heart': 3.0, 'dance': 22.0, 'forward_jump': 2.4, 'right_flip': 2.4, 'forward_flip': 2.0, 'backflip': 1.8}
FLIP_WALK_S, UPRIGHT_WALK_S = 2.0, 2.0
SIT_EXIT_S, WAVE_LOWER_S, UPRIGHT_LOWER_S = 3.7, 0.4, 0.6
PUBLISH_PERIOD_S, STEP_S = 0.2, 0.01
JOINT_NAMES = tuple(f'{leg}_{part}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for part in ('hip', 'thigh', 'calf'))


def _ok(message):
    return ModeReply(True, message)


class FakeGo2:
    def __init__(self, now=0.0, ros_domain_id=1, robot='go2-demo', publish_period=PUBLISH_PERIOD_S, ai_gait='walk'):
        """Select the AI/navigation gait reported by the simulated firmware."""
        self._lock = threading.Lock()
        self.ai_gait = ai_gait
        self.now = now
        self.ros_domain_id = ros_domain_id   # the domain this "process" joined (MotionService compares it)
        self.node_domain = ros_domain_id     # what the node reports in /go2/status
        self.robot = robot
        self.mode, self.protective, self.reason, self.pending = 'passive', False, '', None
        self.ai_agent = self.navigation = False
        self.transition_at = now
        self.passive_after_exit = self.flip_walk_pending = False
        self.sit_exit_at = self.wave_lowered_at = self.upright_lowered_at = None
        self.exit_gait_until = self.upright_until = None
        # health and environment; tests flip these
        self.imu_valid, self.joints_valid, self.calibration_active, self.tilted = True, True, False, False
        self.leg_errors = ['', '', '', '']
        self.frozen = False      # True: time runs and status publishes, but no controller stage completes
        self._last_velocity = None
        self.requests = []       # (now, request, accepted, message) for assertions
        self.publish_period = publish_period
        self._next_publish = now + publish_period
        self._published = None
        self._publish()          # transient local: a subscriber gets the current snapshot at once

    # ---- Go2Link ----
    def status(self):
        with self._lock:
            return self._published

    def set_mode(self, request):
        with self._lock:
            reply = self._set_mode(request)
            self.requests.append((self.now, request, reply.accepted, reply.message))
            return reply

    def send_velocity(self, source, vx, vy, yaw):
        with self._lock:
            forwarded = (source == 'ai_agent' and self.ai_agent) or (source == 'navigation' and self.navigation)
            if forwarded and self.mode in ('walk', self.ai_gait) and not self.protective:
                self._last_velocity = (self.now, vx, vy, yaw)

    # ---- test / demo helpers ----
    @property
    def last_velocity(self):
        with self._lock:
            return self._last_velocity

    def fault(self, reason='motor 4 feedback stale age=0.400000'):
        """A controller-detected fault: protective crouch from any active mode."""
        with self._lock:
            if self.mode != 'passive' and not self.protective:
                self._crouch(reason)

    def advance(self, dt):
        with self._lock:
            end = self.now + dt
            while self.now < end - 1e-12:
                self.now = min(end, self.now + STEP_S)
                if not self.frozen:
                    self._tick()
                if self.now >= self._next_publish - 1e-9:
                    self._publish()
                    while self._next_publish <= self.now + 1e-9:
                        self._next_publish += self.publish_period

    # ---- node.cpp ----
    def _fields(self):
        return dict(robot=self.robot, ros_domain_id=self.node_domain, board_profile='new_usbmotor', backend='mock',
                    mode=self.mode, protective_crouch=self.protective, reason=self.reason,
                    navigation_enabled=self.navigation, ai_agent_enabled=self.ai_agent,
                    calibration_active=self.calibration_active, imu_valid=self.imu_valid,
                    imu_age_ms=1.0 if self.imu_valid else -1.0,
                    joints=[dict(name=name, valid=self.joints_valid, position_anchored=self.joints_valid,
                                 feedback_age_ms=2.0 if self.joints_valid else -1.0) for name in JOINT_NAMES],
                    leg_errors=list(self.leg_errors))

    def _publish(self):
        self._published = Go2Status.from_json(json.dumps(self._fields()), self.now)

    def _set_mode(self, request):
        if request not in KNOWN:
            return ModeReply(False, 'unknown mode')
        mode = ('passive' if request in ('passive', 'passive_direct') else
                self.ai_gait if request in AI_REQUESTS else target_of(request))
        reply = self._controller_set_mode(mode, finish_motion=request == 'passive')
        if reply.accepted:
            navigation, ai_agent = request == 'navigation', request == 'ai_agent'
            if navigation != self.navigation or ai_agent != self.ai_agent:
                self._last_velocity = None   # the node zeroes the cached velocity on a source change
            self.navigation, self.ai_agent = navigation, ai_agent
        return reply

    # ---- controller.cpp ----
    def _controller_set_mode(self, next_mode, finish_motion):
        requesting_passive = next_mode == 'passive'
        healthy = self.joints_valid and self.imu_valid
        if requesting_passive:
            if self.mode == 'passive':
                return _ok('already passive')
            if self.protective:
                return _ok('crouch already in progress; BRAKE follows')
            flip_recovery = self.mode in FLIP_MODES
            exit_gait = self.exit_gait_until is not None or self.upright_until is not None or self.flip_walk_pending
            has_exit = (self.mode in ('handstand', 'leggedstand', 'wave', 'sit', 'rollover') + PLAYED_OUT
                        or flip_recovery or exit_gait)
            if finish_motion and healthy and (has_exit or self.passive_after_exit):
                if self.passive_after_exit:
                    return _ok('motion exit before crouch and passive already requested')
                self.passive_after_exit = True
                if flip_recovery or self.mode == 'rollover' or exit_gait:
                    self.reason = 'finishing recovery before crouch and passive'
                    return _ok(self.reason)
                next_mode = 'stand'
            else:
                self.pending = None
                self._crouch('user requested passive')
                return _ok('passive requested')
        if self.protective:
            return ModeReply(False, 'protective crouch is in progress')
        if next_mode in ('crouch', 'stand'):
            self.pending = None
        if not self.joints_valid:
            return ModeReply(False, 'motor 0 feedback invalid')
        if not self.imu_valid:
            return ModeReply(False, 'fresh body IMU required')
        if next_mode == 'rollover' and not self.tilted:
            return ModeReply(False, 'rollover requires |roll| > 60 deg or |pitch| > 60 deg')
        if not requesting_passive:
            self.passive_after_exit = False
        if self.mode == 'sit' and (next_mode != 'sit' or self.sit_exit_at is not None):
            self.pending = next_mode
            if self.sit_exit_at is None:
                self.sit_exit_at = self.now + SIT_EXIT_S
            self.reason = 'sit recovery before ' + next_mode
            return _ok(self.reason)
        if self.mode in PLAYED_OUT and next_mode != self.mode:
            self.pending = next_mode
            self.reason = 'finishing motion before ' + next_mode
            return _ok(self.reason)
        if self.mode == 'wave' and (next_mode == 'stand' or self.passive_after_exit):
            if self.wave_lowered_at is None:
                self.wave_lowered_at = self.now + WAVE_LOWER_S
            self.reason = 'lowering wave paw before recovery'
            return _ok(self.reason)
        if self.mode == 'handstand' and (next_mode != self.mode or self.upright_lowered_at is not None):
            self.pending = None
            if self.upright_lowered_at is None:
                self.upright_lowered_at = self.now + UPRIGHT_LOWER_S
            self.reason = 'BackStandEnd before FreeWalk'
            return _ok(self.reason)
        if next_mode == self.mode and not (self.mode == 'leggedstand' and self.upright_lowered_at is not None):
            # A same-mode selection cancels an automatic exit gait and re-raises a lowering wave;
            # the reason is left as it was.
            self.exit_gait_until, self.flip_walk_pending = None, False
            if next_mode == 'wave' and self.wave_lowered_at is not None:
                self.wave_lowered_at, self.reason = None, ''
            return _ok('already in requested mode')
        if self.mode == 'leggedstand':
            self.pending = None
            if self.upright_lowered_at is None:
                self.upright_lowered_at = self.now + UPRIGHT_LOWER_S
            self.reason = 'lowering HandStand before FreeWalk'
            return _ok(self.reason)
        if next_mode in NEEDS_FIXSTAND:
            ready = (next_mode not in FRESH_FIXSTAND and self.mode == 'stand'
                     and self.now - self.transition_at >= FIXSTAND_S)
            if not ready:
                self.pending = next_mode
                if self.mode != 'stand' or next_mode in FRESH_FIXSTAND:
                    self._enter('stand')
                self.reason = 'FixStand before ' + next_mode
                return _ok('FixStand started; target mode ' + next_mode + ' will start after transition')
        self.pending = None
        self._enter(next_mode)
        return _ok('mode set to ' + next_mode)

    def _enter(self, mode):
        self.mode, self.transition_at, self.protective = mode, self.now, False
        self.sit_exit_at = self.wave_lowered_at = self.upright_lowered_at = None
        self.exit_gait_until = self.upright_until = None
        self.flip_walk_pending = False
        self.reason = 'backflip phases running; ready/takeoff/landing are internal' if mode == 'backflip' else ''

    def _crouch(self, reason):
        self.passive_after_exit = False
        self._enter('stand')
        self.protective, self.reason = True, reason

    def _passive(self, reason):
        self._enter('passive')
        self.pending, self.passive_after_exit, self.reason = None, False, reason

    def _finish_skill(self):
        target, self.pending = self.pending or 'stand', None
        if target in NEEDS_FIXSTAND:
            self._enter('stand')
            self.pending, self.reason = target, 'skill recovery complete; FixStand before ' + target
        else:
            self._enter(target)
            self.reason = 'skill recovery complete'

    def _tick(self):
        now, elapsed = self.now, self.now - self.transition_at
        if self.protective:
            if elapsed >= PROTECTIVE_S:
                self._passive('protective crouch complete; cause: ' + self.reason)
        elif self.pending and self.mode == 'stand' and elapsed >= FIXSTAND_S:
            target, flip_walk = self.pending, self.flip_walk_pending and self.pending == 'walk'
            self.pending = None
            self._enter(target)
            if flip_walk:
                self.exit_gait_until = now + FLIP_WALK_S
                self.reason = 'flip recovery; Walk for 2 s before FixStand'
        elif self.mode == 'wave' and self.wave_lowered_at is not None and now >= self.wave_lowered_at:
            self._enter('stand')
        elif self.mode == 'sit' and self.sit_exit_at is not None and now >= self.sit_exit_at:
            self._finish_skill()
        elif self.mode == 'free_walk' and self.upright_until is not None and now >= self.upright_until:
            self.pending = None
            self._enter('stand')
            self.reason = 'upright recovery complete; FixStand'
        elif self.mode == 'walk' and self.exit_gait_until is not None and now >= self.exit_gait_until:
            self.pending = None
            self._enter('stand')
            self.reason = 'exit gait complete; FixStand'
        elif self.mode in PLAYED_OUT and elapsed >= SKILL_S[self.mode]:
            self._finish_skill()
        elif self.mode in FLIP_MODES and elapsed >= SKILL_S[self.mode]:
            self._enter('stand')
            self.pending, self.flip_walk_pending, self.reason = 'walk', True, 'flip complete; FixStand before Walk'
        elif self.mode in UPRIGHT_MODES and self.upright_lowered_at is not None and now >= self.upright_lowered_at:
            lowered = self.mode
            self._enter('free_walk')
            self.upright_until = now + UPRIGHT_WALK_S
            self.reason = ('BackStandEnd complete; FreeWalk for 2 s before FixStand' if lowered == 'handstand'
                           else 'HandStand lowered; FreeWalk for 2 s before FixStand')
        if self.passive_after_exit and not self.protective and (
                (self.mode == 'stand' and not self.pending)
                or (self.mode == 'rollover' and now - self.transition_at >= ROLLOVER_S)):
            self._crouch('user requested passive')
        if self.mode == 'passive':
            self.navigation = self.ai_agent = False   # node.cpp control_tick


class RealTimeTicker:
    """Advance a FakeGo2 with wall-clock time for desk demos."""

    def __init__(self, fake, period=0.05):
        self.fake, self.period = fake, period
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='fake-go2', daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1)

    def _run(self):
        last = time.monotonic()
        while not self._stop.wait(self.period):
            now = time.monotonic()
            self.fake.advance(now - last)
            last = now
