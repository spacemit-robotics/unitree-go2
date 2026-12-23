"""Velocity-driven body actions: rotate_relative and move_relative.

Navigation lives in actions/navigate.py. The runtime owns the
whole feedback loop: one command per tick through the velocity gate onto the ai_agent source,
heading from the body IMU, stop on any doubt.  The brain only submits and waits for action.end; the
lease is its watchdog (body/1); there is no poll watchdog.

Walk ownership comes from safety/ownership.py: velocity reaches the walk policy only while our
last accepted request is ai_agent, /go2/status shows ai_agent_enabled and the controller is in
walk with no transition queued (`Ownership.drives`).  Requesting a skill clears the node's
ai_agent flag, so a turn after sit/wave first requests ai_agent again ('entering').

Localization is optional. With the world pose present, drift and travelled distance come from
it. Without it, turns use the IMU and fore-aft motion uses leg odometry when available.
Commanded-speed integration is reported separately as an estimate.
"""
from __future__ import annotations

import logging
import math
import os
import uuid

from ..errors import RuntimeRejected
from ..safety import readiness

log = logging.getLogger(__name__)

TURN_RATE_RAD_S, TURN_MIN_RATE_RAD_S = 0.6, 0.45
TURN_RESUME_FACTOR = 1.5        # once zeroed inside the tolerance, turn again only past this much of it
SETTLE_S = 0.8                  # still this long at the target before the leg counts
LEG_TIMEOUT_S = 25.0
WALK_ENTRY_TIMEOUT_S = 8.0      # sit -> walk under ai_agent: sit exit (<= 3.7 s) + FixStand 1 s
# handstand/leggedstand exits drop the queued target and park in stand; ask for ai_agent once more
# after the stand has settled this long.
REENTRY_STAND_S = 1.2
HEADING_JUMP_RAD = 0.25         # heading jumps this large between ticks are a sensor fault
POSE_JUMP_M = 0.3               # localization jumps this large between ticks are a localization fault
LIMITS = dict(heading_error_rad=0.12, position_drift_m=0.15)


def env_speed(name, default, low, high, unit='m/s'):
    """A walk speed from the runtime's environment (calibration runs); out of range refuses to start."""
    raw = os.environ.get(name, '').strip()
    if not raw:
        return default
    value = float(raw)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name}={raw} is outside {low}..{high} {unit}')
    return value


# Straight walks: cruise, creep over the last stretch (never faster than the cruise of that axis), IMU heading hold.
# Tape test (Go2, walk policy): commanded 0.3 / 0.5 / 0.7 m/s walked 0.17 / 0.34 / 0.30 m/s, so
# the cruise is 0.5 (the fastest real gait) and the creep 0.3; below that the gait barely advances.
WALK_SPEED_M_S = env_speed('GO2_WALK_SPEED_M_S', 0.5, 0.1, 0.8)
WALK_CREEP_M_S = env_speed('GO2_WALK_CREEP_M_S', 0.3, 0.1, 0.8)
CREEP_ZONE_M = 0.15
# Fore-aft walks can coast 0.062 to 0.175 m after the command goes to zero. Shift the creep zone
# and stop threshold together. Sidesteps lack stride feedback and remain open loop.
WALK_COAST_M = env_speed('GO2_WALK_COAST_M', 0.13, 0.0, 0.3, 'm')
MIN_TRACKING = 0.4              # deadlines assume the body walks at least this fraction of the commanded speed
# Closed on leg strides: no 3 cm of progress in 3 s while commanding means the body is not advancing.
NO_PROGRESS_S, NO_PROGRESS_M = 3.0, 0.03
# The go2 walk policy takes up to 0.4 m/s lateral (policies.yaml walk command_limits). 0.2 sits in the same
# low-command dead zone as the forward walk: a 0.3 m and a 0.5 m sidestep left the dog in place.
SIDESTEP_SPEED_M_S = env_speed('GO2_SIDESTEP_SPEED_M_S', 0.2, 0.1, 0.4)
HEADING_HOLD_GAIN, HEADING_HOLD_MAX_RAD_S = 1.2, 0.3
MOVE_MIN_M, MOVE_MAX_M, MOVE_TIMEOUT_MARGIN_S = 0.1, 3.0, 6.0
MOVE_LIMITS = dict(heading_error_rad=0.12, distance_error_m=0.1)
MOVE_AXES = {'forward': (1.0, 0.0), 'backward': (-1.0, 0.0), 'left': (0.0, 1.0), 'right': (0.0, -1.0)}
MOVE_DIRECTIONS = tuple(MOVE_AXES)


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def rotation_delta(direction, angle_deg):
    if direction not in ('clockwise', 'counterclockwise'):
        raise RuntimeRejected('invalid_rotation_direction')
    if (isinstance(angle_deg, bool) or not isinstance(angle_deg, (int, float))
            or not math.isfinite(angle_deg) or not 1 <= angle_deg <= 360):
        raise RuntimeRejected('invalid_rotation_angle')
    return math.radians(angle_deg) * (-1 if direction == 'clockwise' else 1)


def request_walk(service, go2):
    """Skills leave ai_agent. Ask for it again unless we still drive; True while the go2 has to get there."""
    if service.ownership.drives(go2):
        return False
    reply = service.request_mode('ai_agent')
    if not reply.accepted and not reply.unknown:  # no reply: entering times out if it never happens (E-8)
        raise RuntimeRejected(reply.message if reply.message in ("stop_latched", "not_owned") else "go2_rejected")
    return True


def move_delta(direction, distance_m):
    """(unit body-frame axis, distance) for a straight walk or sidestep request."""
    if direction not in MOVE_DIRECTIONS:
        raise RuntimeRejected('invalid_move_direction')
    if (isinstance(distance_m, bool) or not isinstance(distance_m, (int, float))
            or not math.isfinite(distance_m) or not MOVE_MIN_M <= distance_m <= MOVE_MAX_M):
        raise RuntimeRejected('invalid_move_distance')
    return MOVE_AXES[direction], float(distance_m)


class VelocityRunner:
    """Common start guards, walk entry, watchdogs, motion tracking and the final zero."""

    max_drift_m = LIMITS['position_drift_m']   # None for actions whose point is to travel
    # True for actions that do not steer by the IMU heading (navigation steers by the stack's own pose): a heading
    # jump re-anchors instead of ending the action.  The BMI270 driver resets its attitude after a
    # >50 ms sample gap (drv_spi_bmi270.c:959-960), the yaw snaps to 180° while the gyro reads zero.
    tolerates_heading_reset = False

    def __init__(self):
        self.tracks = {}   # action_key -> mutable tracking state (unwrapped heading, targets, timers)

    def first_phase(self):
        return 'turning'

    def start(self, record, parameters, service):
        now, go2 = service.clock(), service.link.status()
        if go2 is None:
            raise RuntimeRejected('go2_status_missing')
        phase = service.ownership.phase(go2)
        if phase in ('running', 'recovering'):
            raise RuntimeRejected('skill_' + phase)
        t = service.telemetry.snapshot(now)
        if not readiness.stopped(t, now):
            raise RuntimeRejected('robot_still_moving')
        if not readiness.heading_fresh(t, now):
            raise RuntimeRejected('heading_unavailable')
        pose = dict(t.pose) if readiness.pose_fresh(t, now) else None
        track = self.begin(record, parameters, t.heading_rad, now)
        entering = request_walk(service, go2)
        service.gate.open_for(record['action_key'], service.epoch)
        track.update(origin_pose=pose, origin_heading=t.heading_rad, heading=t.heading_rad,
                     previous_heading=t.heading_rad, started=now, leg_started=now, settled_at=None,
                     entered_at=None if entering else now, ticked_at=now, commanded=(0.0, 0.0),
                     travel=dict(x=0.0, y=0.0), path_m=0.0, stand_since=None, reentered=False)
        self.tracks[record['action_key']] = track
        service.update(record, state='executing', phase='entering' if entering else self.first_phase(),
                       start_pose=pose, final_pose=pose, position_drift_m=0.0,
                       drift_source='localization' if pose is not None else 'commanded_velocity',
                       initial_heading_rad=round(t.heading_rad, 4), final_heading_rad=round(t.heading_rad, 4),
                       feedback_id=None, requested_at=now)

    def begin(self, record, parameters, heading, now):
        raise NotImplementedError

    def cancel(self, record, reason, service):
        if record['terminal']:
            return
        self.finish(record, service, 'canceled', reason, service.clock())

    def abort(self, record, code, service, state='canceled'):
        """Stop, takeover or the runtime's own time limit: the same final zero as a cancel."""
        if not record['terminal']:
            self.finish(record, service, state, code, service.clock())

    def finish(self, record, service, state, code, now, **fields):
        service.halt(now, 'action_' + state)
        service.gate.close('action_' + state)
        self.tracks.pop(record['action_key'], None)
        service.update(record, state=state, code=code, finished_at=now, **fields)

    def command(self, record, track, service, now, vx, vy, yaw, command_age_s=0.0):
        """One velocity through the gate; remember what actually went out for dead reckoning.
        command_age_s: how old the command is (a planner's output); the gate zeroes stale ones."""
        reason = service.drive(record, (vx, vy, yaw), now, command_age_s)
        track['commanded'] = (vx, vy) if reason == 'open' else (0.0, 0.0)
        return reason

    def guard(self, record, service, now):
        """Return False when the action just ended for a safety reason."""
        go2, ownership = service.link.status(), service.ownership
        if go2 is None or go2.age(now) > ownership.max_status_age_s:
            self.finish(record, service, "failed", "go2_status_stale", now)
            return False
        if go2.protective_crouch:
            self.finish(record, service, "failed", "protective_crouch", now)
            return False
        if go2.calibration_active or not go2.imu_valid:
            self.finish(record, service, "failed", "go2_feedback_invalid", now)
            return False
        if not ownership.owned or ownership.expectation.request != 'ai_agent':
            self.finish(record, service, "failed", "ownership_lost", now)
            return False
        if end := service.epoch_end(record['epoch']):
            self.finish(record, service, *end, now)
            return False
        if record['phase'] != 'entering' and not ownership.drives(go2):
            # Still ours but no longer walking (e.g. the controller's stale-feedback hold drops walk to stand).
            self.finish(record, service, "failed", "walk_mode_lost", now)
            return False
        return True

    def track_motion(self, record, track, t, go2, now, driving):
        """Unwrapped heading, dead-reckoned travel and drift from the start; None when the heading is untrustworthy."""
        if not readiness.heading_fresh(t, now):
            # Report whether heading feedback went stale or jumped.
            log.warning(
                "%s：航向反馈不新鲜（%s s 没更新，门限 %g s）",
                record["action_key"],
                f"{now - t.heading_at:.2f}" if math.isfinite(t.heading_at) else "从没",
                readiness.MAX_FEEDBACK_AGE_S,
            )
            return None
        delta = angle(t.heading_rad - track['previous_heading'])
        if abs(delta) > HEADING_JUMP_RAD:
            log.warning("%s：航向一拍跳了 %.2f rad（门限 %g），离上一拍 %.3f s%s", record['action_key'], delta,
                        HEADING_JUMP_RAD, now - track['ticked_at'],
                        "：这个动作不靠 IMU 航向，重新对齐、接着走" if self.tolerates_heading_reset else "")
            if not self.tolerates_heading_reset:
                return None
            delta = 0.0     # the jump is the sensor's, not the body's: keep the unwrapped heading where it was
        track['previous_heading'] = t.heading_rad
        track['heading'] += delta
        dt, track['ticked_at'] = max(0.0, now - track['ticked_at']), now
        vx, vy = track['commanded']
        if driving:
            # The controller consumes velocity only while walking; integrate in the start frame.
            h = track['heading'] - track['origin_heading']
            track['travel']['x'] += (vx * math.cos(h) - vy * math.sin(h)) * dt
            track['travel']['y'] += (vx * math.sin(h) + vy * math.cos(h)) * dt
            track['path_m'] += math.hypot(vx, vy) * dt
        if track['origin_pose'] is not None and readiness.pose_fresh(t, now):
            drift = math.hypot(t.pose['x'] - track['origin_pose']['x'], t.pose['y'] - track['origin_pose']['y'])
            record['final_pose'] = dict(t.pose)
        else:
            drift = math.hypot(track['travel']['x'], track['travel']['y'])
        record.update(position_drift_m=round(drift, 3), final_heading_rad=round(t.heading_rad, 4))
        return drift

    @staticmethod
    def yaw_command(error):
        return math.copysign(min(TURN_RATE_RAD_S, max(TURN_MIN_RATE_RAD_S, abs(error))), error)

    def poll(self, record, service, now):
        if record['terminal']:
            return
        if not self.guard(record, service, now):
            return
        go2, track = service.link.status(), self.tracks.get(record['action_key'])
        if track is None:
            self.finish(record, service, "failed", "runner_state_lost", now)
            return
        t = service.telemetry.snapshot(now)
        driving = service.ownership.drives(go2)
        drift = self.track_motion(record, track, t, go2, now, driving)
        if drift is None:
            self.finish(record, service, "failed", "heading_feedback_lost", now)
            return
        if record['phase'] == 'entering':
            self.enter_walk(record, track, go2, service, now, driving)
            return
        if self.max_drift_m is not None and drift > self.max_drift_m:
            self.finish(record, service, "failed", "position_drift", now)
            return
        self.step(record, track, t, service, now)

    def enter_walk(self, record, track, go2, service, now, driving):
        """Wait for our ai_agent request to reach walk; evidence only from snapshots after the request."""
        fresh = go2.received_at > record['requested_at']
        if fresh and driving:
            track['entered_at'] = now
            service.update(record, phase=self.first_phase())
            return
        if now - record['requested_at'] > WALK_ENTRY_TIMEOUT_S:
            self.finish(record, service, 'failed', 'walk_entry_timeout', now)
            return
        parked = fresh and go2.mode == 'stand' and go2.ai_agent_enabled and service.ownership.phase(go2) == 'idle'
        if not parked:
            track['stand_since'] = None
            return
        if track['stand_since'] is None:
            track['stand_since'] = now
        if not track['reentered'] and now - track['stand_since'] >= REENTRY_STAND_S:
            # The handstand/leggedstand exit ends in stand and drops the queued walk; ask once more.
            track['reentered'] = True
            service.request_mode('ai_agent')

    def step(self, record, track, t, service, now):
        raise NotImplementedError

    def turn_toward(self, record, track, t, service, now, target):
        """Drive the yaw error to zero, then require stillness for SETTLE_S; returns True once settled.

        Zero the turn at the tolerance boundary. Resume only beyond TURN_RESUME_FACTOR times
        the tolerance so small heading fluctuations do not keep resetting the settle timer.
        The wider threshold stays within the final verification limit.
        """
        error = target - track['heading']
        holding = track.get('holding', False)
        limit = track['tolerance']
        if holding:
            limit = max(limit, min(TURN_RESUME_FACTOR * limit, LIMITS['heading_error_rad'] - 0.01))
        if abs(error) > limit:
            if holding:
                track['resumes'] = track.get('resumes', 0) + 1
            track['holding'], track['settled_at'] = False, None
            self.command(record, track, service, now, 0.0, 0.0, self.yaw_command(error))
            return False
        if not holding:
            track['holding'], track['held_since'] = True, now
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        if not readiness.stopped(t, now):
            track['settled_at'] = None
            return False
        if track['settled_at'] is None:
            track['settled_at'] = now
        return now - track['settled_at'] >= SETTLE_S


class RotationRunner(VelocityRunner):
    capability_id = 'rotate_relative'

    def describe(self):
        return dict(capability_id=self.capability_id, standard_id='motion.rotate_relative', version='1', kind='motion',
            title='原地转', description='以起始朝向为基准原地转过给定角度后停住；航向来自机体 IMU', risk_class='normal',
            input_schema=dict(type='object', properties={
                'direction': {'type': 'string', 'enum': ['clockwise', 'counterclockwise']},
                'angle_deg': {'type': 'number', 'minimum': 1, 'maximum': 360, 'default': 90}},
                required=['direction'], additionalProperties=False),
            expected_effects=['relative_heading_reached'], resumable=False,
            max_duration_s=LEG_TIMEOUT_S + WALK_ENTRY_TIMEOUT_S)

    def begin(self, record, parameters, heading, now):
        if set(parameters) != {'direction', 'angle_deg'}:
            raise RuntimeRejected('invalid_parameters')
        delta = rotation_delta(parameters['direction'], parameters['angle_deg'])
        record.update(direction=parameters['direction'], angle_deg=parameters['angle_deg'],
                      requested_angle_rad=delta, actual_angle_rad=0.0, heading_error_rad=abs(delta),
                      target_heading_rad=round(angle(heading + delta), 4), turns_completed=0, captures_count=0)
        # A tiny requested turn cannot pass without measurable progress.
        return dict(delta=delta, target=heading + delta, tolerance=min(.07, abs(delta) / 4))

    def step(self, record, track, t, service, now):
        record.update(actual_angle_rad=round(track['heading'] - track['origin_heading'], 4),
                      heading_error_rad=round(abs(track['target'] - track['heading']), 4))
        if now - track['entered_at'] > LEG_TIMEOUT_S:
            # Distinguish repeated corrections from failure to settle.
            left = math.degrees(abs(track['target'] - track['heading']))
            where = (f"出零等停稳等了 {now - track['held_since']:.1f} s" if track.get('holding') else '还在转')
            still = '关节静止' if t.speed_m_s < readiness.STOPPED_SPEED_M_S else '关节在动'
            detail = (
                f"还差 {left:.1f}°（容差 {math.degrees(track['tolerance']):.1f}°），{where}，"
                f"进了容差又出去重转 {track.get('resumes', 0)} 次；{still}、偏航角速度 {t.yaw_rate_rad_s:.2f} rad/s"
            )
            self.finish(record, service, "failed", "turn_timeout", now, timeout_detail=detail)
            return
        if self.turn_toward(record, track, t, service, now, track['target']):
            self.finish(record, service, 'succeeded', 'completed', now, turns_completed=1,
                        feedback_id=uuid.uuid4().hex)


class MoveRunner(VelocityRunner):
    """Straight walk or sidestep holding the start heading.

    Distance source, fixed when the walk starts: localization when it runs; else, walking forward or
    backward, the leg-stride odometer (go2/stride.py, closed loop); else (sidesteps, no joint feedback)
    the commanded-speed integral.
    """

    capability_id = 'move_relative'
    max_drift_m = None

    def first_phase(self):
        return 'walking'

    def describe(self):
        return dict(capability_id=self.capability_id, standard_id='motion.move_relative', version='1', kind='motion',
            title='走一段', description='保持当前朝向前进、后退或向左右横移给定距离后停住；航向用机体 IMU 保持。'
                                      '前后走的距离由腿部步幅估计（实测误差约 ±7%），横移只按下发速度估计、核验不了',
            risk_class='normal',
            input_schema=dict(type='object', properties={
                'direction': {'type': 'string', 'enum': list(MOVE_DIRECTIONS)},
                'distance_m': {'type': 'number', 'minimum': MOVE_MIN_M, 'maximum': MOVE_MAX_M, 'default': 1.0}},
                required=['direction'], additionalProperties=False),
            expected_effects=['relative_distance_reached'], resumable=False,
            max_duration_s=round(MOVE_MAX_M / (min(WALK_SPEED_M_S, SIDESTEP_SPEED_M_S) * MIN_TRACKING)
                                 + CREEP_ZONE_M / WALK_CREEP_M_S + MOVE_TIMEOUT_MARGIN_S + WALK_ENTRY_TIMEOUT_S, 1))

    def begin(self, record, parameters, heading, now):
        if set(parameters) != {'direction', 'distance_m'}:
            raise RuntimeRejected('invalid_parameters')
        axis, distance = move_delta(parameters['direction'], parameters['distance_m'])
        record.update(direction=parameters['direction'], distance_m=parameters['distance_m'], traveled_m=0.0,
                      distance_remaining_m=distance, distance_error_m=None, heading_error_rad=0.0,
                      distance_source='commanded_velocity')
        cruise = WALK_SPEED_M_S if axis[0] else SIDESTEP_SPEED_M_S
        # Walks shorter than twice the coast never reach the creep speed: zero halfway (a guess, not measured).
        coast = min(WALK_COAST_M, distance / 2) if axis[0] else 0.0
        return dict(axis=axis, cruise=cruise, distance=distance, target=heading, previous_traveled=0.0, deadline=None,
                    stride_origin=None, progress=None, coast=coast)

    def traveled(self, track, t, now):
        """(distance walked along the start heading, its source), or (None, failure code)."""
        origin = track['origin_pose']
        if origin is not None and readiness.pose_fresh(t, now):
            (ux, uy), c, s = track['axis'], math.cos(origin['yaw']), math.sin(origin['yaw'])
            traveled = ((t.pose['x'] - origin['x']) * (ux * c - uy * s)
                        + (t.pose['y'] - origin['y']) * (ux * s + uy * c))
            source = 'localization'
        elif track['stride_origin'] is not None:
            if not readiness.stride_fresh(t, now):
                return None, 'stride_feedback_lost'
            traveled, source = t.stride_distance_m - track['stride_origin'], 'leg_stride'
        else:
            traveled, source = track['path_m'], 'commanded_velocity'
        if abs(traveled - track['previous_traveled']) > POSE_JUMP_M:
            return None, 'pose_feedback_jump'
        track['previous_traveled'] = traveled
        return traveled, source

    @staticmethod
    def stalled(track, traveled, now):
        """True when a stride-closed walk has not advanced NO_PROGRESS_M in NO_PROGRESS_S."""
        if track['progress'] is None or traveled - track['progress'][1] >= NO_PROGRESS_M:
            track['progress'] = (now, traveled)
            return False
        return now - track['progress'][0] > NO_PROGRESS_S

    def step(self, record, track, t, service, now):
        if track['deadline'] is None:
            # First walking tick: fix the distance source and the time budget.
            if track['origin_pose'] is None and track['axis'][0] and readiness.stride_fresh(t, now):
                track['stride_origin'] = t.stride_distance_m
            track['deadline'] = (track['entered_at'] + track['distance'] / (track['cruise'] * MIN_TRACKING)
                                 + CREEP_ZONE_M / min(WALK_CREEP_M_S, track['cruise']) + MOVE_TIMEOUT_MARGIN_S)
        if now > track['deadline']:
            self.finish(record, service, "failed", "walk_timeout", now)
            return
        traveled, source = self.traveled(track, t, now)
        if traveled is None:
            self.finish(record, service, "failed", source, now)
            return
        remaining = track['distance'] - traveled
        if source == 'leg_stride' and remaining > 0 and self.stalled(track, traveled, now):
            self.finish(record, service, "failed", "no_progress", now, traveled_m=round(traveled, 3))
            return
        error = angle(track['target'] - track['heading'])
        record.update(traveled_m=round(traveled, 3), distance_remaining_m=round(max(0.0, remaining), 3),
                      heading_error_rad=round(abs(error), 4), distance_source=source)
        # Zero early by the coast where the distance is measured; an open-loop estimate stops with the command.
        coast = track['coast'] if source != 'commanded_velocity' else 0.0
        if remaining > coast:
            track['settled_at'] = None
            speed = track['cruise'] if remaining > coast + CREEP_ZONE_M else min(WALK_CREEP_M_S, track['cruise'])
            yaw = max(-HEADING_HOLD_MAX_RAD_S, min(HEADING_HOLD_MAX_RAD_S, HEADING_HOLD_GAIN * error))
            (ux, uy) = track['axis']
            self.command(record, track, service, now, ux * speed, uy * speed, yaw)
            return
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        if not readiness.stopped(t, now):
            track['settled_at'] = None
            return
        if track['settled_at'] is None:
            track['settled_at'] = now
        if now - track['settled_at'] < SETTLE_S:
            return
        if coast and remaining > MOVE_LIMITS['distance_error_m']:
            # Stopped still short by more than the tolerance: this body rolls on much less than WALK_COAST_M.
            # Walk the rest once without the early zero (what the walk did before there was one).
            log.info('%s：提前 %.2f m 出零后停在差 %.2f m 的地方（滑得比预计短），不提前量再补一段',
                     record['action_key'], coast, remaining)
            track['coast'], track['settled_at'] = 0.0, None
            return
        self.finish(record, service, 'succeeded', 'completed', now, feedback_id=uuid.uuid4().hex,
                    distance_error_m=round(traveled - track['distance'], 3))


def motion_runners():
    return [RotationRunner(), MoveRunner()]
