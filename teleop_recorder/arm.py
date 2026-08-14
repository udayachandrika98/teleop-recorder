"""A minimal simulated robot arm used as a teleoperation target.

The arm is deliberately simple -- revolute joints in a plane, no dynamics.
The point of this project is the *data collection* pipeline around the arm,
not the physics.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


class JointLimitError(ValueError):
    """Raised when a commanded position is outside the joint's travel."""


@dataclass(frozen=True)
class Joint:
    name: str
    lower: float  # radians
    upper: float  # radians
    max_velocity: float  # radians / second

    def clamp(self, position: float) -> float:
        return max(self.lower, min(self.upper, position))

    def contains(self, position: float) -> bool:
        return self.lower <= position <= self.upper


# A 3-link planar arm. Link lengths are in metres.
DEFAULT_JOINTS = (
    Joint("shoulder", -math.pi / 2, math.pi / 2, max_velocity=1.5),
    Joint("elbow", -2.4, 2.4, max_velocity=2.0),
    Joint("wrist", -math.pi, math.pi, max_velocity=3.0),
)
DEFAULT_LINKS = (0.30, 0.25, 0.10)


@dataclass
class Arm:
    """Forward-kinematics-only arm model with joint and velocity limits."""

    joints: tuple[Joint, ...] = DEFAULT_JOINTS
    links: tuple[float, ...] = DEFAULT_LINKS
    positions: list[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        if len(self.joints) != len(self.links):
            raise ValueError(
                f"{len(self.joints)} joints but {len(self.links)} links -- must match"
            )
        if not self.positions:
            self.positions = [0.0] * len(self.joints)
        elif len(self.positions) != len(self.joints):
            raise ValueError("initial positions do not match joint count")

    @property
    def dof(self) -> int:
        return len(self.joints)

    def joint_names(self) -> list[str]:
        return [j.name for j in self.joints]

    def apply(self, deltas: list[float], dt: float) -> list[float]:
        """Apply per-joint deltas (radians) over `dt` seconds.

        Deltas are clamped to each joint's velocity limit and then to its
        travel limits, so this can never drive the arm into an invalid state.
        Returns the new joint positions.
        """
        if len(deltas) != self.dof:
            raise ValueError(f"expected {self.dof} deltas, got {len(deltas)}")
        if dt <= 0:
            raise ValueError("dt must be positive")

        new_positions = []
        for joint, current, delta in zip(self.joints, self.positions, deltas, strict=True):
            max_step = joint.max_velocity * dt
            step = max(-max_step, min(max_step, delta))
            new_positions.append(joint.clamp(current + step))

        self.positions = new_positions
        return list(self.positions)

    def end_effector(self) -> tuple[float, float]:
        """Forward kinematics -- (x, y) of the tool tip in metres."""
        x = y = angle = 0.0
        for position, length in zip(self.positions, self.links, strict=True):
            angle += position
            x += length * math.cos(angle)
            y += length * math.sin(angle)
        return x, y

    def reset(self) -> None:
        self.positions = [0.0] * self.dof
