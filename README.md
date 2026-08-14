<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17">
  <img src="https://img.shields.io/badge/build-CMake-064F8C?logo=cmake&logoColor=white" alt="CMake">
  <img src="https://img.shields.io/badge/License-MIT-green" alt="License">
  <img src="https://img.shields.io/badge/tests-32%20passing-brightgreen" alt="Tests">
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

Written in C++17 because that's what robotics runs on — the same reason ROS, most controller
stacks and every real-time loop live there.

## Build

```bash
git clone https://github.com/udayachandrika98/teleop-recorder
cd teleop-recorder
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

**No dependencies** — C++17 standard library only, including a small hand-written JSON
parser. Requires CMake 3.16+ and any of GCC, Clang or MSVC.

Run the tests:

```bash
ctest --test-dir build --output-on-failure
```

## Use it

Record a take:

```bash
$ ./build/teleop-recorder record -o episodes/pick_01.jsonl --task pick-place --name chandrika --duration 4
recorded 80 frames (3.95s) -> episodes/pick_01.jsonl
```

Quality-gate the dataset:

```bash
$ ./build/teleop-recorder validate episodes/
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
$ ./build/teleop-recorder stats episodes/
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

Episodes are newline-delimited JSON: one header record, then one record per frame. A long
recording streams to disk frame by frame and stays readable even if the session is
interrupted mid-take.

```jsonl
{"episode_id": "742d0108424c", "joint_names": ["shoulder", "elbow", "wrist"], "notes": "", "operator": "chandrika", "target_hz": 20, "task": "pick-place", "type": "header"}
{"action": [0, 0.034641, 0.034641], "ee_x": 0.64961, "ee_y": 0.015581, "gripper": 0, "positions": [0, 0.034641, 0.034641], "t": 0, "type": "frame"}
```

## Design notes

**The JSON layer is hand-written.** The standard library has no JSON support, and pulling in
a dependency for a format this small would weigh more than the code it replaces.
[`json.hpp`](include/teleop/json.hpp) is a `std::variant`-based value type with a recursive
descent parser — about 250 lines including the serialiser.

**NaN and Infinity survive a round trip.** They aren't valid JSON, and most parsers reject
them. But episodes recorded from faulty hardware *contain* them, and the `finite` gate exists
precisely to find them — a parser that refuses to load a corrupt episode makes the corruption
invisible instead of catchable. There's a test pinning this.

**Keys are emitted in sorted order** because the object is a `std::map`. That makes output
byte-deterministic, which matters when diffing episodes or checksumming a dataset.

**The arm is deliberately trivial.** A 3-link planar model with forward kinematics, joint
travel limits and velocity limits — no dynamics, no collisions. The interesting part of this
project is the data pipeline around the arm, not the physics.

**Recording is deterministic.** Time is derived from the target sample rate rather than read
from a wall clock, so a recording is reproducible and the test suite never sleeps.

**Input is injectable.** An operator is a `std::function<std::vector<double>(size_t, double)>`.
Real teleoperation input comes from a leader arm, VR controllers or a gamepad; two scripted
operators (`sine`, `idle`) ship with the project so it runs headless anywhere, including CI.

**Limits are enforced at the arm, not the recorder.** `Arm::apply()` clamps to velocity limits
first, then travel limits, so the simulator can never produce an out-of-range state. The
`joint_limits` gate exists to catch bad data arriving from *elsewhere* — a real robot, or a
hand-edited file.

## Tests

```bash
$ ./build/teleop_tests
................................

32 passed (32 tests)
```

Covers the JSON parser (round-tripping, escapes, malformed input, NaN preservation, typed
accessor errors), kinematics, velocity and travel clamping, JSONL serialisation, and every
quality gate — including the negative cases: NaN injection, reversed timestamps, oversized
frame gaps, and mismatched joint counts.

The harness is [`tests/check.hpp`](tests/check.hpp), ~100 lines of self-registering test
cases. GoogleTest would have been a heavier dependency than the thing being tested.

CI builds on Linux and macOS across GCC and Clang, with `-Wall -Wextra -Wpedantic`.

## Roadmap

- [ ] Gamepad and leader-arm input sources
- [ ] Export to LeRobot / HDF5 dataset formats
- [ ] Episode replay with a visualiser
- [ ] Per-operator quality dashboards

> Previously implemented in Python — see the git history if you want the comparison.

## License

MIT
