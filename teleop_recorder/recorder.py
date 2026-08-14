"""Drives an arm from an operator input source and records the result.

Real teleoperation input comes from a leader arm, VR controllers or a
gamepad. To keep this project runnable anywhere (including CI) the input
source is an injectable callable, and a few scripted operators are provided.
"""

from __future__ import annotations

import math
import uuid
from collections.abc import Callable

from .arm import Arm
from .episode import Episode, Frame

# An operator maps (step_index, elapsed_seconds) -> per-joint deltas.
Operator = Callable[[int, float], list[float]]


def sine_operator(dof: int, amplitude: float = 0.04, period: float = 4.0) -> Operator:
    """A smooth scripted operator -- each joint sweeps at its own phase."""

    def operate(step: int, t: float) -> list[float]:
        return [
            amplitude * math.sin(2 * math.pi * (t / period) + joint * math.pi / dof)
            for joint in range(dof)
        ]

    return operate


def idle_operator(dof: int) -> Operator:
    """An operator that never moves -- useful for exercising the idle gate."""

    def operate(step: int, t: float) -> list[float]:
        return [0.0] * dof

    return operate


def record(
    arm: Arm,
    operator: Operator,
    task: str,
    operator_name: str,
    duration: float = 5.0,
    hz: float = 20.0,
    episode_id: str | None = None,
) -> Episode:
    """Run one take and return the recorded episode.

    Time is simulated from the target rate rather than read from a clock, so
    a recording is deterministic and reproducible.
    """
    if duration <= 0:
        raise ValueError("duration must be positive")
    if hz <= 0:
        raise ValueError("hz must be positive")

    dt = 1.0 / hz
    steps = int(duration * hz)

    episode = Episode(
        episode_id=episode_id or uuid.uuid4().hex[:12],
        task=task,
        operator=operator_name,
        joint_names=arm.joint_names(),
        target_hz=hz,
    )

    for step in range(steps):
        t = step * dt
        action = operator(step, t)
        positions = arm.apply(action, dt)
        ee_x, ee_y = arm.end_effector()
        episode.add(
            Frame(
                t=round(t, 6),
                positions=[round(p, 6) for p in positions],
                action=[round(a, 6) for a in action],
                ee_x=round(ee_x, 6),
                ee_y=round(ee_y, 6),
            )
        )

    return episode
