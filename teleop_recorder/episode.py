"""Episode data model and JSONL serialisation.

One episode == one continuous teleoperation take. Episodes are stored as
JSONL so that a long recording can be streamed to disk frame by frame and
still be readable if the session is interrupted.

Layout on disk::

    {"type": "header", "episode_id": ..., "operator": ..., ...}
    {"type": "frame", "t": 0.0, "positions": [...], "action": [...], ...}
    {"type": "frame", "t": 0.05, ...}
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path


@dataclass
class Frame:
    """A single timestep of a teleoperation episode."""

    t: float  # seconds since episode start
    positions: list[float]  # joint positions after the action was applied
    action: list[float]  # commanded per-joint deltas
    ee_x: float  # end-effector x, metres
    ee_y: float  # end-effector y, metres
    gripper: float = 0.0  # 0.0 open .. 1.0 closed

    def to_json(self) -> str:
        payload = {"type": "frame", **asdict(self)}
        return json.dumps(payload)


@dataclass
class Episode:
    """A recorded take, plus the metadata a dataset needs to be useful."""

    episode_id: str
    task: str
    operator: str
    joint_names: list[str]
    target_hz: float
    frames: list[Frame] = field(default_factory=list)
    notes: str = ""

    def add(self, frame: Frame) -> None:
        self.frames.append(frame)

    @property
    def duration(self) -> float:
        return self.frames[-1].t if self.frames else 0.0

    @property
    def frame_count(self) -> int:
        return len(self.frames)

    def header(self) -> dict:
        return {
            "type": "header",
            "episode_id": self.episode_id,
            "task": self.task,
            "operator": self.operator,
            "joint_names": self.joint_names,
            "target_hz": self.target_hz,
            "notes": self.notes,
        }

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8") as handle:
            handle.write(json.dumps(self.header()) + "\n")
            for frame in self.frames:
                handle.write(frame.to_json() + "\n")
        return path

    @classmethod
    def load(cls, path: str | Path) -> Episode:
        path = Path(path)
        header: dict | None = None
        frames: list[Frame] = []

        with path.open(encoding="utf-8") as handle:
            for lineno, line in enumerate(handle, start=1):
                line = line.strip()
                if not line:
                    continue
                try:
                    record = json.loads(line)
                except json.JSONDecodeError as exc:
                    raise ValueError(f"{path}:{lineno} is not valid JSON") from exc

                kind = record.pop("type", None)
                if kind == "header":
                    header = record
                elif kind == "frame":
                    frames.append(Frame(**record))
                else:
                    raise ValueError(f"{path}:{lineno} has unknown record type {kind!r}")

        if header is None:
            raise ValueError(f"{path} has no header record")

        return cls(frames=frames, **header)
