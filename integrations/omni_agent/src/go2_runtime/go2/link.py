"""What the runtime needs from the go2 node; the ROS implementation and the fake share this surface."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol

from .status import Go2Status


@dataclass(frozen=True)
class ModeReply:
    accepted: bool
    message: str
    unknown: bool = False    # sent but no reply: the node may have taken it (not a rejection, envelope E-8)


class Go2Link(Protocol):
    def status(self) -> Optional[Go2Status]:
        """Latest /go2/status snapshot, or None before the first message."""

    def set_mode(self, mode: str) -> ModeReply:
        """Call /go2/set_mode and wait for the reply."""

    def send_velocity(self, source: str, vx: float, vy: float, yaw: float) -> None:
        """Publish a Twist on the AI input. The ROS adapter rejects any source other than ai_agent."""
