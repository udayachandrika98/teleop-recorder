import math

import pytest

from teleop_recorder.arm import DEFAULT_JOINTS, Arm
from teleop_recorder.episode import Episode, Frame
from teleop_recorder.quality import (
    Severity,
    check_dropped_frames,
    check_finite,
    check_idle,
    check_joint_limits,
    check_monotonic_time,
    validate,
)
from teleop_recorder.recorder import idle_operator, record, sine_operator


def make_episode(frames, hz=20.0):
    return Episode(
        episode_id="test",
        task="reach",
        operator="tester",
        joint_names=["a", "b", "c"],
        target_hz=hz,
        frames=frames,
    )


def frame(t, positions=None, action=None):
    return Frame(
        t=t,
        positions=positions or [0.0, 0.0, 0.0],
        action=action or [0.01, 0.01, 0.01],
        ee_x=0.5,
        ee_y=0.0,
    )


def test_clean_recording_passes_all_gates():
    episode = record(Arm(), sine_operator(3), "reach", "tester", duration=5.0, hz=20.0)
    report = validate(episode, joints=DEFAULT_JOINTS)
    assert report.passed, [str(i) for i in report.errors]


def test_nan_is_rejected():
    episode = make_episode([frame(i * 0.05) for i in range(20)])
    episode.frames[7].positions[1] = math.nan
    issues = check_finite(episode)
    assert len(issues) == 1
    assert issues[0].frame_index == 7
    assert issues[0].severity is Severity.ERROR


def test_backwards_timestamp_is_rejected():
    episode = make_episode([frame(0.0), frame(0.05), frame(0.04)])
    issues = check_monotonic_time(episode)
    assert len(issues) == 1
    assert issues[0].frame_index == 2


def test_dropped_frame_gap_is_detected():
    # 50ms is the target period at 20Hz; a 300ms gap is well past tolerance.
    episode = make_episode([frame(0.0), frame(0.05), frame(0.35)])
    issues = check_dropped_frames(episode)
    assert len(issues) == 1
    assert "gap" in issues[0].message


def test_small_jitter_is_tolerated():
    episode = make_episode([frame(0.0), frame(0.05), frame(0.108)])
    assert check_dropped_frames(episode) == []


def test_out_of_range_joint_is_rejected():
    episode = make_episode([frame(0.0, positions=[99.0, 0.0, 0.0])])
    issues = check_joint_limits(episode, DEFAULT_JOINTS)
    assert len(issues) == 1
    assert "shoulder" in issues[0].message


def test_idle_recording_warns_but_does_not_fail():
    episode = record(Arm(), idle_operator(3), "reach", "tester", duration=5.0, hz=20.0)
    report = validate(episode, joints=DEFAULT_JOINTS)
    assert report.passed  # idle is a warning, not an error
    assert any(i.check == "idle" for i in report.warnings)


def test_too_few_frames_is_rejected():
    report = validate(make_episode([frame(0.0), frame(0.05)]))
    assert not report.passed
    assert any(i.check == "not_empty" for i in report.errors)


@pytest.mark.parametrize("bad_hz", [0.0, -5.0])
def test_dropped_frame_check_is_inert_without_a_target_rate(bad_hz):
    episode = make_episode([frame(0.0), frame(9.0)], hz=bad_hz)
    assert check_dropped_frames(episode) == []


def test_idle_check_handles_empty_episode():
    assert check_idle(make_episode([])) == []
