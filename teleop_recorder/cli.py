"""Command line interface: record, validate and summarise episodes."""

from __future__ import annotations

import argparse
import statistics
import sys
from pathlib import Path

from .arm import DEFAULT_JOINTS, Arm
from .episode import Episode
from .quality import validate
from .recorder import idle_operator, record, sine_operator


def _episode_paths(path: str) -> list[Path]:
    """Accept either a single episode file or a directory of them."""
    target = Path(path)
    return sorted(target.glob("*.jsonl")) if target.is_dir() else [target]


def cmd_record(args: argparse.Namespace) -> int:
    arm = Arm()
    operator = (
        idle_operator(arm.dof) if args.operator == "idle" else sine_operator(arm.dof)
    )
    episode = record(
        arm=arm,
        operator=operator,
        task=args.task,
        operator_name=args.name,
        duration=args.duration,
        hz=args.hz,
        episode_id=args.episode_id,
    )
    path = episode.save(args.output)
    print(f"recorded {episode.frame_count} frames ({episode.duration:.2f}s) -> {path}")
    return 0


def cmd_validate(args: argparse.Namespace) -> int:
    paths = _episode_paths(args.path)
    if not paths:
        print(f"no .jsonl episodes found in {args.path}", file=sys.stderr)
        return 2

    failed = 0
    for path in paths:
        episode = Episode.load(path)
        report = validate(episode, joints=DEFAULT_JOINTS)
        status = "PASS" if report.passed else "FAIL"
        print(f"{status}  {path.name}  ({episode.frame_count} frames)")
        for issue in report.issues:
            print(f"        {issue}")
        if not report.passed:
            failed += 1

    print(f"\n{len(paths) - failed}/{len(paths)} episodes passed")
    return 1 if failed else 0


def cmd_stats(args: argparse.Namespace) -> int:
    paths = _episode_paths(args.path)
    if not paths:
        print(f"no .jsonl episodes found in {args.path}", file=sys.stderr)
        return 2

    durations, counts = [], []
    for path in paths:
        episode = Episode.load(path)
        durations.append(episode.duration)
        counts.append(episode.frame_count)

    print(f"episodes      : {len(paths)}")
    print(f"total frames  : {sum(counts)}")
    print(f"total duration: {sum(durations):.1f}s")
    print(f"mean duration : {statistics.mean(durations):.2f}s")
    if len(durations) > 1:
        print(f"stdev duration: {statistics.stdev(durations):.2f}s")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="teleop-recorder",
        description="Record, quality-gate and summarise teleoperation episodes.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    rec = sub.add_parser("record", help="record a scripted teleoperation episode")
    rec.add_argument("-o", "--output", required=True, help="output .jsonl path")
    rec.add_argument("--task", default="reach", help="task label for the episode")
    rec.add_argument("--name", default="unknown", help="operator name")
    rec.add_argument("--duration", type=float, default=5.0, help="seconds to record")
    rec.add_argument("--hz", type=float, default=20.0, help="target sample rate")
    rec.add_argument("--operator", choices=("sine", "idle"), default="sine")
    rec.add_argument("--episode-id", default=None, help="fixed id (default: random)")
    rec.set_defaults(func=cmd_record)

    val = sub.add_parser("validate", help="run quality gates over episodes")
    val.add_argument("path", help="an episode file or a directory of them")
    val.set_defaults(func=cmd_validate)

    sts = sub.add_parser("stats", help="summarise a dataset")
    sts.add_argument("path", help="an episode file or a directory of them")
    sts.set_defaults(func=cmd_stats)

    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
