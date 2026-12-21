"""Body feedback freshness and the stopped test, independent of who owns the controller.

Readiness needs the go2 node's own feedback only: joints, IMU health and the IMU heading.
The world pose from localization is optional evidence (drift checks, distance when it runs);
the navigation block is the only consumer that requires it.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Protocol

MAX_FEEDBACK_AGE_S = 0.3
STOPPED_SPEED_M_S, STOPPED_YAW_RATE_RAD_S, STOPPED_SETTLE_S = 0.04, 0.08, 0.4


@dataclass(frozen=True)
class Telemetry:
    pose: Optional[dict]  # {'x', 'y', 'yaw'} (+ 'z' from the bridge) in the world frame from localization, or None
    pose_at: float              # monotonic time of the pose sample
    imu_at: float
    imu_ok: bool
    joints_at: float
    speed_m_s: float
    yaw_rate_rad_s: float
    stable_since: Optional[float]  # when the body last fell below the stopped thresholds
    heading_rad: Optional[float] = None   # body yaw from the IMU orientation, (-pi, pi]; None without orientation
    heading_at: float = -math.inf
    stride_distance_m: Optional[float] = None   # cumulative unsigned walked distance from leg strides (go2/stride.py)
    stride_at: float = -math.inf


class TelemetrySource(Protocol):
    def snapshot(self, now: float) -> Telemetry:
        """Latest body feedback."""


def fresh(at, now):
    return math.isfinite(at) and now - at <= MAX_FEEDBACK_AGE_S


def heading_fresh(t, now):
    return t.heading_rad is not None and math.isfinite(t.heading_rad) and fresh(t.heading_at, now)


def pose_fresh(t, now):
    """A usable world pose: present, finite and recent."""
    return (isinstance(t.pose, dict) and fresh(t.pose_at, now)
            and all(isinstance(t.pose.get(k), (int, float)) and not isinstance(t.pose[k], bool)
                    and math.isfinite(t.pose[k]) for k in ('x', 'y', 'yaw')))


def stride_fresh(t, now):
    return t.stride_distance_m is not None and math.isfinite(t.stride_distance_m) and fresh(t.stride_at, now)


def issues(t, now):
    """Reasons the robot is not ready, in the order the operator should fix them."""
    found = []
    if not t.imu_ok or not fresh(t.imu_at, now):
        found.append('body_imu_unhealthy')
    elif not heading_fresh(t, now):
        found.append('body_heading_unavailable')
    if not fresh(t.joints_at, now):
        found.append('joint_feedback_stale')
    return found


def stopped(t, now):
    return bool(fresh(t.imu_at, now) and fresh(t.joints_at, now)
                and math.isfinite(t.speed_m_s) and t.speed_m_s < STOPPED_SPEED_M_S
                and abs(t.yaw_rate_rad_s) < STOPPED_YAW_RATE_RAD_S
                and t.stable_since is not None and now - t.stable_since >= STOPPED_SETTLE_S)


def wrap(value):
    return math.atan2(math.sin(value), math.cos(value))


class FakeTelemetry:
    """A still robot with an IMU heading and (by default) a world pose; tests move it explicitly,
    or `follow(link)` integrates the fake go2's commands."""

    COMMAND_MAX_AGE_S = 0.3

    def __init__(self, pose=None, localized=True):
        self.pose = dict(x=0.0, y=0.0, z=0.0, yaw=0.0) if pose is None else dict(pose)
        self.localized = localized   # False: no world pose, the IMU heading is all there is
        self.strides = False         # True: report a leg-stride distance like RosTelemetry does
        self.tracking = 1.0          # fraction of the commanded linear speed the fake body really walks
        self.coast_m = 0.0           # after a fore-aft command drops to zero the body rolls on this far
        self._coast_left, self._coast_vx = 0.0, 0.0
        self.stride_distance_m = 0.0
        self.speed_m_s, self.yaw_rate_rad_s = 0.0, 0.0
        self.stale = False
        self.imu_ok = True
        self.heading_offset = 0.0    # IMU heading minus the body's true yaw (an attitude reset moves only this)
        # The test port's effects.set deviate: the body gets stuck after this much travel / turn (None: never).
        self.travel_budget_m, self.turn_budget_rad = None, None
        self.stable_since = -10.0
        self._link, self._integrated_at = None, None

    def follow(self, link):
        """Move the fake body with the velocities the fake go2 accepted (kinematic, no dynamics)."""
        self._link = link
        return self

    def _integrate(self, now):
        if self._link is None:
            return
        if self._integrated_at is None:
            self._integrated_at = now
            return
        previous_at, self._integrated_at = self._integrated_at, now
        dt = now - previous_at
        command = self._link.last_velocity
        vx = vy = yaw = 0.0
        # The fake go2's own clock: its /go2/status stamp only moves on the 5 Hz publish.
        if command is not None and 0 <= self._link.now - command[0] <= self.COMMAND_MAX_AGE_S:
            _, vx, vy, yaw = command
        vx, vy = vx * self.tracking, vy * self.tracking
        if self.coast_m > 0 and dt > 0:
            if abs(vx) > 1e-9:
                self._coast_left, self._coast_vx = self.coast_m, vx
            elif self._coast_left > 0:
                # zero command: keep the last speed until the coast distance is used up (the real go2 takes
                # 0.06-0.18 m to stop from the creep speed)
                roll = min(self._coast_left, abs(self._coast_vx) * dt)
                self._coast_left -= roll
                vx = math.copysign(roll / dt, self._coast_vx)
        if self.travel_budget_m is not None:
            if self.travel_budget_m <= 0:
                vx = vy = 0.0
            self.travel_budget_m -= math.hypot(vx, vy) * dt
        if self.turn_budget_rad is not None:
            if self.turn_budget_rad <= 0:
                yaw = 0.0
            self.turn_budget_rad -= abs(yaw) * dt
        self.pose['yaw'] += yaw * dt
        self.stride_distance_m += abs(vx) * dt     # strides see the fore-aft walk only
        heading = self.pose['yaw']
        self.pose['x'] += (vx * math.cos(heading) - vy * math.sin(heading)) * dt
        self.pose['y'] += (vx * math.sin(heading) + vy * math.cos(heading)) * dt
        self.speed_m_s, self.yaw_rate_rad_s = math.hypot(vx, vy), yaw
        moving = self.speed_m_s >= STOPPED_SPEED_M_S or abs(yaw) >= STOPPED_YAW_RATE_RAD_S
        if moving:
            self.stable_since = None
        elif self.stable_since is None:
            # Integration is lazy (per snapshot): the body stopped when its last command expired, not now.
            stopped_at = previous_at if command is None else max(previous_at, command[0] + self.COMMAND_MAX_AGE_S)
            self.stable_since = min(now, stopped_at)

    def snapshot(self, now):
        self._integrate(now)
        at = now - 5.0 if self.stale else now
        return Telemetry(dict(self.pose) if self.localized else None, at, at, self.imu_ok, at,
                         self.speed_m_s, self.yaw_rate_rad_s, self.stable_since,
                         heading_rad=wrap(self.pose['yaw'] + self.heading_offset), heading_at=at,
                         stride_distance_m=self.stride_distance_m if self.strides else None, stride_at=at)
