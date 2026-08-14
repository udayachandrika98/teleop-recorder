import math

import pytest

from teleop_recorder.arm import DEFAULT_JOINTS, Arm, Joint
from teleop_recorder.episode import Episode, Frame
from teleop_recorder.recorder import record, sine_operator


def test_velocity_limit_caps_a_large_delta():
    arm = Arm()
    # shoulder max_velocity is 1.5 rad/s, so 0.1s allows at most 0.15 rad
    arm.apply([10.0, 0.0, 0.0], dt=0.1)
    assert arm.positions[0] == pytest.approx(0.15)


def test_joint_travel_limit_is_never_exceeded():
    arm = Arm()
    for _ in range(100):
        arm.apply([5.0, 5.0, 5.0], dt=0.5)
    for joint, position in zip(DEFAULT_JOINTS, arm.positions, strict=True):
        assert joint.contains(position)


def test_forward_kinematics_at_rest_extends_along_x():
    arm = Arm()
    x, y = arm.end_effector()
    assert x == pytest.approx(sum(arm.links))
    assert y == pytest.approx(0.0)


def test_forward_kinematics_folds_upward():
    arm = Arm(positions=[math.pi / 2, 0.0, 0.0])
    x, y = arm.end_effector()
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(sum(arm.links))


def test_mismatched_joints_and_links_are_rejected():
    with pytest.raises(ValueError, match="must match"):
        Arm(joints=DEFAULT_JOINTS, links=(0.3, 0.2))


def test_wrong_delta_count_is_rejected():
    with pytest.raises(ValueError, match="expected 3 deltas"):
        Arm().apply([0.1], dt=0.05)


def test_non_positive_dt_is_rejected():
    with pytest.raises(ValueError, match="dt must be positive"):
        Arm().apply([0.1, 0.1, 0.1], dt=0.0)


def test_episode_round_trips_through_disk(tmp_path):
    original = record(Arm(), sine_operator(3), "pick", "chandrika", duration=2.0, hz=20.0)
    path = original.save(tmp_path / "ep.jsonl")

    loaded = Episode.load(path)

    assert loaded.episode_id == original.episode_id
    assert loaded.task == "pick"
    assert loaded.operator == "chandrika"
    assert loaded.frame_count == original.frame_count
    assert loaded.frames[5].positions == original.frames[5].positions
    assert loaded.duration == pytest.approx(original.duration)


def test_loading_a_file_without_a_header_fails(tmp_path):
    path = tmp_path / "headerless.jsonl"
    path.write_text(Frame(0.0, [0, 0, 0], [0, 0, 0], 0.0, 0.0).to_json() + "\n")
    with pytest.raises(ValueError, match="no header"):
        Episode.load(path)


def test_loading_malformed_json_reports_the_line_number(tmp_path):
    path = tmp_path / "broken.jsonl"
    path.write_text('{"type": "header", "episode_id": "x", "task": "t", '
                    '"operator": "o", "joint_names": [], "target_hz": 20, "notes": ""}\n'
                    "{not json}\n")
    with pytest.raises(ValueError, match=r":2 is not valid JSON"):
        Episode.load(path)


def test_recording_produces_the_expected_frame_count():
    episode = record(Arm(), sine_operator(3), "reach", "tester", duration=3.0, hz=30.0)
    assert episode.frame_count == 90
    assert episode.duration == pytest.approx(3.0 - 1 / 30)


def test_custom_joint_clamps_symmetrically():
    joint = Joint("test", -1.0, 1.0, max_velocity=1.0)
    assert joint.clamp(5.0) == 1.0
    assert joint.clamp(-5.0) == -1.0
    assert joint.clamp(0.5) == 0.5
