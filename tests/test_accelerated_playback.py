import logging
import math

import pytest

from litearm_tool_trajectory.playback import (
    DEFAULT_MAX_JOINT_SPEED,
    PlaybackError,
    PlaybackStats,
    max_playback_speed,
    play,
)
from litearm_tool_trajectory.trajectory import (
    GripperEvent,
    GripperSample,
    Sample,
    Trajectory,
)

from _fakes import FakeArm, FakeClock, FakeGripper


def make_7j(speeds=(0.0,) * 7, *, events=(), gripper_samples=()):
    """Two-sample 7-joint trajectory at 1 rad/s per unit of ``speeds``."""
    speeds = tuple(float(v) for v in speeds)
    return Trajectory(
        samples=[
            Sample(0.0, (0.0,) * 7, (0.0,) * 7),
            Sample(1.0, speeds, speeds),
        ],
        n_joints=7,
        source="zero_g",
        rate_hz=100.0,
        events=events,
        gripper_samples=gripper_samples,
    )


def make_2j():
    """Two-joint, 1 s trajectory: path slope 2 rad/s, recorded dq 4 rad/s."""
    return Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.5, (1.0, 1.0), (4.0, 4.0)),
            Sample(1.0, (2.0, 2.0), (4.0, 4.0)),
        ],
        n_joints=2,
        source="zero_g",
        rate_hz=100.0,
    )


def test_play_accepts_accelerated_speed_at_the_limit_boundary() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = make_7j((DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6)

    stats = play(
        arm, trajectory, rate_hz=100.0, speed=2.0, approach=False,
        settle_s=0.0, hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == pytest.approx(2.0)
    assert stats.frames == 51
    # Tick 25 is 0.5 s at 2x: halfway along the recorded path.
    assert arm.joint_follow_calls[25][0][0] == pytest.approx(
        DEFAULT_MAX_JOINT_SPEED[0] / 4.0)
    assert arm.joint_follow_calls[25][1][0] == pytest.approx(
        DEFAULT_MAX_JOINT_SPEED[0] / 2.0)
    assert arm.joint_follow_calls[-1][1][0] == pytest.approx(
        DEFAULT_MAX_JOINT_SPEED[0])


def test_play_rejects_speed_just_above_the_limit_boundary() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = make_7j((DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6)

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=2.000001, approach=False,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "precondition"
    assert info.value.max_speed == pytest.approx(2.0)


def test_play_accepts_a_speed_within_rounding_tolerance_of_the_limit() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    # limit / peak lands one ulp below 2.0, which the tolerance accepts.
    peak = math.nextafter(DEFAULT_MAX_JOINT_SPEED[0] / 2.0, math.inf)
    trajectory = make_7j((peak,) + (0.0,) * 6)

    stats = play(
        arm, trajectory, rate_hz=100.0, speed=2.0, approach=False,
        settle_s=0.0, hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == pytest.approx(2.0)
    assert stats.frames == 51


def test_play_rejects_untrackable_speed_before_any_motion() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = make_7j((DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6)

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=3.0, approach=True,
             clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.stage == "precondition"
    assert exc.joint_index == 0
    assert exc.joint_speed == pytest.approx(DEFAULT_MAX_JOINT_SPEED[0] / 2.0)
    assert exc.speed_limit == pytest.approx(DEFAULT_MAX_JOINT_SPEED[0])
    assert exc.requested_speed == 3.0
    assert exc.max_speed == pytest.approx(2.0)
    assert exc.sample_total == 2
    assert "max safe speed 2x" in str(exc)
    assert arm.get_state_calls == 0
    assert arm.enable_calls == 0
    assert arm.joint_follow_calls == []
    assert arm.movej_sync_calls == []


def test_play_preflight_reports_the_binding_joint() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    # Joint 2 (limit 5.864) with a 2.932 rad/s peak caps at 2x; joints 0 and
    # 5 have larger caps.
    limit = DEFAULT_MAX_JOINT_SPEED[2]
    trajectory = make_7j((1.0, 0.0, limit / 2.0, 0.0, 0.0, 4.0, 0.0))

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=2.5, approach=False,
             clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.joint_index == 2
    assert exc.speed_limit == pytest.approx(limit)
    assert exc.max_speed == pytest.approx(2.0)


def test_play_preflight_checks_recorded_dq_as_well_as_the_path_slope() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    # The path does not move, but the recorded velocity feed-forward claims
    # the joint is at the limit already.
    trajectory = Trajectory(
        samples=[
            Sample(0.0, (0.0,) * 7, (0.0,) * 7),
            Sample(
                1.0, (0.0,) * 7,
                (DEFAULT_MAX_JOINT_SPEED[0],) + (0.0,) * 6),
        ],
        n_joints=7,
        source="zero_g",
        rate_hz=100.0,
    )

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=1.5, approach=False,
             clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.joint_index == 0
    assert exc.joint_speed == pytest.approx(DEFAULT_MAX_JOINT_SPEED[0])
    assert exc.max_speed == pytest.approx(1.0)


def test_play_preflight_checks_the_secant_slope_when_dq_is_zero() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = Trajectory(
        samples=[
            Sample(0.0, (0.0,) * 7, (0.0,) * 7),
            Sample(1.0, (DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6,
                   (0.0,) * 7),
        ],
        n_joints=7,
        source="zero_g",
        rate_hz=100.0,
    )

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=3.0, approach=False,
             clock=clock, sleep=clock.sleep)

    assert info.value.max_speed == pytest.approx(2.0)


def test_play_does_not_preflight_speeds_up_to_one() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = make_7j((100.0,) + (0.0,) * 6)

    stats = play(
        arm, trajectory, rate_hz=100.0, speed=1.0, approach=False,
        settle_s=0.0, hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == 1.0
    assert stats.frames == 101


def test_play_clamp_speed_plays_at_the_trackable_maximum(caplog) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    trajectory = make_7j((DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6)

    with caplog.at_level(logging.WARNING):
        stats = play(
            arm, trajectory, rate_hz=100.0, speed=5.0, clamp_speed=True,
            approach=False, settle_s=0.0, hold_mode="move",
            clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == pytest.approx(2.0)
    assert stats.frames == 51
    assert arm.joint_follow_calls[-1][1][0] == pytest.approx(
        DEFAULT_MAX_JOINT_SPEED[0])
    # Tick 25 is 0.5 s at 2x: the halfway point of the recorded path.
    assert arm.joint_follow_calls[25][0][0] == pytest.approx(
        DEFAULT_MAX_JOINT_SPEED[0] / 4.0)
    assert "clamping to 2x" in caplog.text


def test_play_clamp_speed_never_slows_below_real_time() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=7, enabled=True)
    # The recording itself exceeds the joint-0 limit at 1x (max speed 0.63x).
    trajectory = make_7j((10.0,) + (0.0,) * 6)

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=1.5, clamp_speed=True, approach=False,
             clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.stage == "precondition"
    assert exc.max_speed == pytest.approx(DEFAULT_MAX_JOINT_SPEED[0] / 10.0)
    assert "does not slow playback below 1x" in str(exc)
    assert arm.joint_follow_calls == []

    # Speeds up to 1x stay unchecked, as documented.
    stats = play(arm, trajectory, speed=1.0, approach=False, hold=False,
                 clock=clock, sleep=clock.sleep)
    assert stats.effective_speed == 1.0


def test_play_clamp_speed_scales_events_and_gripper_rates() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    trajectory = make_2j().with_events((GripperEvent(1, "grasp", 8.0),))
    trajectory = trajectory.with_gripper_samples((
        GripperSample(0.0, 10.0),
        GripperSample(1.0, 30.0),
    ))

    # Peak speed is the recorded dq 4 rad/s; a 8 rad/s limit caps at 2x.
    stats = play(
        arm, trajectory, rate_hz=100.0, speed=4.0, clamp_speed=True,
        max_joint_speed=8.0, approach=False, hold=False, gripper=gripper,
        clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == pytest.approx(2.0)
    assert stats.frames == 51
    # Tick 25 (0.5 s at 2x) opens the event with a zero-velocity hold frame at
    # the interpolated pose; tick 24 was still the scaled stream.
    assert [call[0] for call in gripper.calls] == ["grasp"]
    assert arm.joint_follow_calls[24][1] == pytest.approx([7.68, 7.68])
    assert arm.joint_follow_calls[25][0] == pytest.approx([1.0, 1.0])
    assert arm.joint_follow_calls[25][1] == pytest.approx([0.0, 0.0])
    assert any(call[1] == pytest.approx([8.0, 8.0])
               for call in arm.joint_follow_calls[25:])
    # The 20 mm/s channel at 1x is streamed at 40 mm/s at the clamped 2x.
    assert gripper.follow_calls[0] == pytest.approx((10.0, 40.0))


def test_play_explicit_scalar_limit_applies_to_2_joint_trajectories() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_2j()

    stats = play(
        arm, trajectory, rate_hz=100.0, speed=2.0, max_joint_speed=10.0,
        approach=False, hold=False, clock=clock, sleep=clock.sleep)

    assert stats.effective_speed == 2.0

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=2.6, max_joint_speed=10.0,
             approach=False, clock=clock, sleep=clock.sleep)

    assert info.value.max_speed == pytest.approx(2.5)
    assert info.value.speed_limit == pytest.approx(10.0)


def test_play_explicit_sequence_limit_picks_the_binding_joint() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_2j()

    with pytest.raises(PlaybackError) as info:
        play(arm, trajectory, speed=2.0, max_joint_speed=(10.0, 4.0),
             approach=False, clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.joint_index == 1
    assert exc.speed_limit == pytest.approx(4.0)
    assert exc.max_speed == pytest.approx(1.0)


@pytest.mark.parametrize(
    "bad",
    [
        True,
        "fast",
        [],
        [1.0, 2.0, 3.0],
        [True, 2.0],
        [None, 1.0],
        [1.0, 0.0],
        [1.0, -1.0],
        [1.0, float("nan")],
        [1.0, float("inf")],
        0.0,
        -2.0,
    ],
)
def test_play_rejects_invalid_max_joint_speed(bad) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError):
        play(arm, make_2j(), max_joint_speed=bad,
             approach=False, clock=clock, sleep=clock.sleep)


def test_max_playback_speed_reports_the_trackable_factor() -> None:
    trajectory = make_7j((DEFAULT_MAX_JOINT_SPEED[0] / 2.0,) + (0.0,) * 6)

    assert max_playback_speed(trajectory) == pytest.approx(2.0)
    assert max_playback_speed(
        trajectory, max_joint_speed=DEFAULT_MAX_JOINT_SPEED[0] / 4.0
    ) == pytest.approx(0.5)
    assert max_playback_speed(
        make_2j(), max_joint_speed=8.0) == pytest.approx(2.0)


def test_max_playback_speed_is_infinite_for_no_motion_or_known_limit() -> None:
    assert max_playback_speed(make_2j()) == math.inf
    assert max_playback_speed(make_7j()) == math.inf


def test_playback_stats_report_the_effective_speed_by_default() -> None:
    stats = PlaybackStats(frames=1, late_ticks=0, elapsed_s=0.0)
    assert stats.effective_speed == 1.0
