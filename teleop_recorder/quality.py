"""Quality gates for recorded episodes.

A teleoperation dataset is only as good as its worst episodes. These checks
run before an episode is accepted so that corrupt or out-of-spec takes are
rejected at collection time rather than discovered during training.

Each check returns a list of Issue objects. An episode passes if it has no
issues at ERROR severity.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .arm import Joint
from .episode import Episode


class Severity(str, Enum):
    WARNING = "warning"
    ERROR = "error"


@dataclass(frozen=True)
class Issue:
    check: str
    severity: Severity
    message: str
    frame_index: int | None = None

    def __str__(self) -> str:
        where = f" (frame {self.frame_index})" if self.frame_index is not None else ""
        return f"[{self.severity.value.upper()}] {self.check}: {self.message}{where}"


@dataclass
class QualityReport:
    episode_id: str
    issues: list[Issue]

    @property
    def errors(self) -> list[Issue]:
        return [i for i in self.issues if i.severity is Severity.ERROR]

    @property
    def warnings(self) -> list[Issue]:
        return [i for i in self.issues if i.severity is Severity.WARNING]

    @property
    def passed(self) -> bool:
        return not self.errors


# --- individual checks -------------------------------------------------


def check_not_empty(episode: Episode, min_frames: int = 10) -> list[Issue]:
    if episode.frame_count < min_frames:
        return [
            Issue(
                "not_empty",
                Severity.ERROR,
                f"only {episode.frame_count} frames, need at least {min_frames}",
            )
        ]
    return []


def check_duration(
    episode: Episode, min_seconds: float = 1.0, max_seconds: float = 600.0
) -> list[Issue]:
    duration = episode.duration
    if duration < min_seconds:
        return [
            Issue(
                "duration",
                Severity.ERROR,
                f"episode is {duration:.2f}s, shorter than the {min_seconds}s minimum",
            )
        ]
    if duration > max_seconds:
        return [
            Issue(
                "duration",
                Severity.WARNING,
                f"episode is {duration:.2f}s, longer than the {max_seconds}s guideline",
            )
        ]
    return []


def check_finite(episode: Episode) -> list[Issue]:
    """NaN or infinity anywhere in the episode makes it unusable for training."""
    issues = []
    for index, frame in enumerate(episode.frames):
        values = [*frame.positions, *frame.action, frame.ee_x, frame.ee_y, frame.gripper]
        if any(math.isnan(v) or math.isinf(v) for v in values):
            issues.append(
                Issue("finite", Severity.ERROR, "frame contains NaN or infinity", index)
            )
    return issues


def check_monotonic_time(episode: Episode) -> list[Issue]:
    issues = []
    for index in range(1, episode.frame_count):
        previous = episode.frames[index - 1].t
        current = episode.frames[index].t
        if current <= previous:
            issues.append(
                Issue(
                    "monotonic_time",
                    Severity.ERROR,
                    f"timestamp went backwards or stalled ({previous:.4f} -> {current:.4f})",
                    index,
                )
            )
    return issues


def check_dropped_frames(episode: Episode, tolerance: float = 2.5) -> list[Issue]:
    """Flag gaps much larger than the target sample period.

    A gap beyond `tolerance` times the expected period means the operator's
    input or the logger stalled, leaving a hole in the trajectory.
    """
    if episode.target_hz <= 0 or episode.frame_count < 2:
        return []

    expected = 1.0 / episode.target_hz
    limit = expected * tolerance
    issues = []
    for index in range(1, episode.frame_count):
        gap = episode.frames[index].t - episode.frames[index - 1].t
        if gap > limit:
            issues.append(
                Issue(
                    "dropped_frames",
                    Severity.ERROR,
                    f"{gap * 1000:.1f}ms gap exceeds {limit * 1000:.1f}ms budget",
                    index,
                )
            )
    return issues


def check_joint_limits(episode: Episode, joints: tuple[Joint, ...]) -> list[Issue]:
    issues = []
    for index, frame in enumerate(episode.frames):
        if len(frame.positions) != len(joints):
            issues.append(
                Issue(
                    "joint_limits",
                    Severity.ERROR,
                    f"frame has {len(frame.positions)} positions, arm has {len(joints)} joints",
                    index,
                )
            )
            continue
        for joint, position in zip(joints, frame.positions, strict=True):
            if not joint.contains(position):
                issues.append(
                    Issue(
                        "joint_limits",
                        Severity.ERROR,
                        f"{joint.name} at {position:.3f} rad is outside "
                        f"[{joint.lower:.3f}, {joint.upper:.3f}]",
                        index,
                    )
                )
    return issues


def check_idle(episode: Episode, threshold: float = 1e-4, max_ratio: float = 0.5) -> list[Issue]:
    """Warn when the operator barely moved -- usually a mis-triggered recording."""
    if episode.frame_count == 0:
        return []

    idle = sum(
        1 for frame in episode.frames if all(abs(a) < threshold for a in frame.action)
    )
    ratio = idle / episode.frame_count
    if ratio > max_ratio:
        return [
            Issue(
                "idle",
                Severity.WARNING,
                f"{ratio:.0%} of frames have no operator input",
            )
        ]
    return []


def validate(episode: Episode, joints: tuple[Joint, ...] | None = None) -> QualityReport:
    """Run every gate and collect the results into one report."""
    issues: list[Issue] = []
    issues += check_not_empty(episode)
    issues += check_duration(episode)
    issues += check_finite(episode)
    issues += check_monotonic_time(episode)
    issues += check_dropped_frames(episode)
    issues += check_idle(episode)
    if joints is not None:
        issues += check_joint_limits(episode, joints)
    return QualityReport(episode_id=episode.episode_id, issues=issues)
