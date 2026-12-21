"""The velocity gate between the planner and /cmd_vel.

Open only for one action key under one ownership epoch; a stale planner command,
a changed epoch, a tripped stop latch or a closed gate all forward zero.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

PLANNER_COMMAND_MAX_AGE_S = 0.3
ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class VelocityLimits:
    linear_m_s: float = 0.5
    lateral_m_s: float = 0.3
    yaw_rad_s: float = 0.8


class VelocityGate:
    def __init__(self, limits=VelocityLimits()):
        self.limits = limits
        self.action_key, self.epoch, self.closed_reason = None, None, 'never_opened'

    @property
    def open(self):
        return self.action_key is not None

    def open_for(self, action_key, epoch):
        self.action_key, self.epoch, self.closed_reason = action_key, epoch, None

    def close(self, reason):
        self.action_key, self.epoch, self.closed_reason = None, None, str(reason)

    def forward(self, command, command_age_s, current_epoch, latched, now=None):
        """Return (velocity, reason); velocity is the clamped command or zero with the reason it was cut."""
        if latched:
            return ZERO, 'stop_latched'
        if not self.open:
            return ZERO, self.closed_reason or 'gate_closed'
        if current_epoch != self.epoch:
            return ZERO, 'epoch_changed'
        if command is None or command_age_s is None or not 0 <= command_age_s <= PLANNER_COMMAND_MAX_AGE_S:
            return ZERO, 'planner_command_stale'
        vx, vy, yaw = command
        if not all(math.isfinite(v) for v in (vx, vy, yaw)):
            return ZERO, 'planner_command_invalid'

        def clamp(v: float, limit: float) -> float:
            return max(-limit, min(limit, v))

        return (clamp(vx, self.limits.linear_m_s), clamp(vy, self.limits.lateral_m_s),
                clamp(yaw, self.limits.yaw_rad_s)), 'open'

    def state(self):
        return dict(open=self.open, action_key=self.action_key, epoch=self.epoch, closed_reason=self.closed_reason)
