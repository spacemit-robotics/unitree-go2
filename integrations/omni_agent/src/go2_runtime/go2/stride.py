"""Leg-stride odometer: walked distance from the go2's joint angles when no localization runs.

Each leg is a sagittal two-link chain (go2 thigh and calf 0.213 m); the foot sits at
x = -l1 sin(thigh) - l2 sin(thigh + calf) ahead of its hip.  While trotting, every foot sweeps its
stride backward in stance and forward in swing, so the fore-aft path of the feet grows with
stride length times step rate.  The odometer adds the mean over the four legs of |dx| between
/joint_states samples (50 Hz) and multiplies by STRIDE_SCALE to get body distance.

It is unsigned (the walk's commanded direction gives the sign) and fore-aft only, so sidesteps keep
the commanded-speed estimate.  Feet barely lift on this gait (about 1 cm), so stance cannot be told
from swing by foot height; the path-length form needs no contact detection.

Calibrated on a Go2 (1.go2_flat walk policy) against a tape: 2 m commanded at
0.3 / 0.5 / 0.7 m/s walked 1.2 / 1.55 / 1.0 m, foot path 1.55 / 1.76 / 1.24 m -> scale 0.81, each
walk within 7 %.  Re-calibrate after a policy or gait change (GO2_STRIDE_SCALE at runtime start).
"""
from __future__ import annotations

import math
import os

THIGH_M = CALF_M = 0.213
LEGS = ('FR', 'FL', 'RR', 'RL')
MAX_FOOT_STEP_M = 0.1   # a foot cannot move 10 cm in one 20 ms sample; such a jump is a feedback glitch


def stride_scale():
    raw = os.environ.get('GO2_STRIDE_SCALE', '').strip()
    if not raw:
        return 0.81
    value = float(raw)
    if not math.isfinite(value) or not 0.3 <= value <= 1.5:
        raise ValueError(f'GO2_STRIDE_SCALE={raw} is outside 0.3..1.5')
    return value


STRIDE_SCALE = stride_scale()


def foot_x(thigh, calf):
    return -THIGH_M * math.sin(thigh) - CALF_M * math.sin(thigh + calf)


class StrideOdometer:
    """Cumulative body distance (m, unsigned) from joint samples; callers take differences."""

    def __init__(self, scale=None):
        self.scale = STRIDE_SCALE if scale is None else scale
        self.distance_m = 0.0
        self.at = -math.inf
        self._feet = None

    def update(self, names, positions, now):
        """Feed one JointState; returns False (and keeps the last good sample) when it is unusable."""
        index = {name: i for i, name in enumerate(names)}
        feet = []
        for leg in LEGS:
            i, j = index.get(leg + '_thigh_joint'), index.get(leg + '_calf_joint')
            if i is None or j is None or max(i, j) >= len(positions):
                return False
            thigh, calf = positions[i], positions[j]
            if not (math.isfinite(thigh) and math.isfinite(calf)):
                return False
            feet.append(foot_x(thigh, calf))
        if self._feet is not None:
            steps = [abs(a - b) for a, b in zip(feet, self._feet)]
            if max(steps) <= MAX_FOOT_STEP_M:
                self.distance_m += self.scale * sum(steps) / len(steps)
        self._feet, self.at = feet, now
        return True
