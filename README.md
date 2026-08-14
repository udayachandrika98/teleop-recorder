<p align="center">
  <img src="https://img.shields.io/badge/Python-3.10+-blue?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/License-MIT-green" alt="License">
  <img src="https://img.shields.io/badge/tests-23%20passing-brightgreen" alt="Tests">
  <img src="https://img.shields.io/badge/dependencies-zero-lightgrey" alt="Dependencies">
</p>

<h1 align="center">teleop-recorder</h1>
<p align="center"><b>Record, quality-gate and summarise robot teleoperation episodes</b></p>

---

Humanoid and manipulation policies are trained on demonstration data collected by human
operators. The bottleneck usually isn't collecting *more* data — it's making sure the data
you collected is actually usable. A dropped frame, a NaN from a flaky encoder, or a take
where the operator never touched the controls will silently poison a training set.

`teleop-recorder` records episodes from a teleoperation session and **rejects bad takes at
collection time**, while the operator is still in the chair to redo them.

## Install

```bash
git clone https://github.com/udayachandrika98/teleop-recorder
cd teleop-recorder
pip install -e ".[dev]"
```

Zero runtime dependencies — the standard library only. `pytest` and `ruff` are dev extras.

## Use it

Record a take:

```bash
$ teleop-recorder record -o episodes/pick_01.jsonl --task pick-place --name chandrika --duration 4
recorded 80 frames (3.95s) -> episodes/pick_01.jsonl
```

Quality-gate the dataset:

```bash
$ teleop-recorder validate episodes/
PASS  good_1.jsonl  (80 frames)
PASS  good_2.jsonl  (80 frames)
PASS  good_3.jsonl  (80 frames)
PASS  idle.jsonl  (80 frames)
        [WARNING] idle: 100% of frames have no operator input

4/4 episodes passed
```

`validate` exits non-zero if any episode fails, so it drops straight into a collection
pipeline or a CI job.

Summarise what you've got:

```bash
$ teleop-recorder stats episodes/
episodes      : 4
total frames  : 320
total duration: 15.8s
mean duration : 3.95s
stdev duration: 0.00s
```

## The quality gates

| Gate | Severity | Catches |
|---|---|---|
| `not_empty` | error | Recordings that never really started |
| `duration` | error / warning | Takes too short to be useful, or suspiciously long |
| `finite` | error | NaN or infinity from a flaky sensor or encoder |
| `monotonic_time` | error | Timestamps that stall or go backwards |
| `dropped_frames` | error | Gaps beyond 2.5× the target sample period |
| `joint_limits` | error | Positions outside the arm's mechanical travel |
| `idle` | warning | Takes where the operator barely moved |

An episode **passes** if it has no `error`-severity issues. Warnings are surfaced but don't
block — an idle take is sometimes intentional, so that's a human call.

## Storage format

Episodes are newline-delimited JSON: one header record, then one record per frame. This
means a long recording streams to disk frame by frame and stays readable even if the
session is interrupted mid-take.

```jsonl
{"type": "header", "episode_id": "f7883cdd3117", "task": "pick-place", "operator": "chandrika", "joint_names": ["shoulder", "elbow", "wrist"], "target_hz": 20.0, "notes": ""}
{"type": "frame", "t": 0.0,  "positions": [0.0, 0.034641, 0.034641], "action": [0.0, 0.034641, 0.034641], "ee_x": 0.64961, "ee_y": 0.015581, "gripper": 0.0}
{"type": "frame", "t": 0.05, "positions": [0.003138, 0.070744, 0.067606], "action": [0.003138, 0.036103, 0.032965], "ee_x": 0.648317, "ee_y": 0.033497, "gripper": 0.0}
```

## Design notes

**The arm is deliberately trivial.** It's a 3-link planar model with forward kinematics,
joint travel limits and velocity limits — no dynamics, no collisions. The interesting part
of this project is the data pipeline around the arm, not the physics.

**Recording is deterministic.** Time is derived from the target sample rate rather than read
from a wall clock, so a recording is reproducible and the test suite doesn't need to sleep.

**Input is injectable.** An operator is just a `(step, elapsed) -> deltas` callable. Real
teleoperation input comes from a leader arm, VR controllers or a gamepad; two scripted
operators (`sine`, `idle`) ship with the project so it runs headless anywhere, including CI.

**Limits are enforced at the arm, not the recorder.** `Arm.apply()` clamps to velocity limits
first, then travel limits, so the simulator can never produce an out-of-range state. The
`joint_limits` gate exists to catch bad data arriving from *elsewhere* — a real robot, or a
hand-edited file.

## Tests

```bash
$ pytest -q
.......................                                                  [100%]
23 passed in 0.04s
```

The suite covers kinematics, velocity and travel clamping, JSONL round-tripping, malformed
input handling, and every quality gate — including the negative cases (NaN injection,
reversed timestamps, oversized frame gaps).

## Roadmap

- [ ] Gamepad and leader-arm input sources
- [ ] Export to LeRobot / HDF5 dataset formats
- [ ] Episode replay with matplotlib visualisation
- [ ] Per-operator quality dashboards

## License

MIT
