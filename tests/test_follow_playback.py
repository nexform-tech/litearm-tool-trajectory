import threading

import pytest

from litearm_tool_trajectory.playback import PlaybackError, play
from litearm_tool_trajectory.trajectory import (
    GripperEvent,
    GripperSample,
    Sample,
    Trajectory,
)

from _fakes import FakeArm, FakeClock, FakeGripper


def make_trajectory(gripper_samples=(), events=()) -> Trajectory:
    return Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.01, (1.0, 1.0), (4.0, 4.0)),
            Sample(0.02, (2.0, 2.0), (4.0, 4.0)),
        ],
        n_joints=2,
        source="zero_g",
        rate_hz=100.0,
        events=events,
        gripper_samples=gripper_samples,
    )


def channel() -> list:
    return [
        GripperSample(0.0, 10.0),
        GripperSample(0.01, 20.0),
        GripperSample(0.02, 30.0),
    ]


def test_play_refuses_a_channel_without_an_adapter() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(PlaybackError, match="continuous gripper channel") as info:
        play(arm, make_trajectory(channel()), approach=False,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "precondition"
    assert info.value.sample_total == 3
    assert arm.get_state_calls == 0
    assert arm.enable_calls == 0
    assert arm.joint_follow_calls == []


def test_play_requires_follow_on_the_adapter() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    class EventsOnly:
        def grasp(self, force_n):
            pass

        def release(self):
            pass

        def stop(self):
            pass

    with pytest.raises(PlaybackError, match=r"follow\(\)"):
        play(arm, make_trajectory(channel()), approach=False,
             gripper=EventsOnly(), clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_requires_stop_on_a_follow_adapter() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    class FollowOnly:
        def follow(self, opening_mm, rate_mm_s=0.0):
            pass

    with pytest.raises(PlaybackError, match=r"stop\(\)"):
        play(arm, make_trajectory(channel()), approach=False,
             gripper=FollowOnly(), clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_refuses_unready_follow_gripper_before_motion() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    gripper.ready = False

    with pytest.raises(PlaybackError) as info:
        play(arm, make_trajectory(channel()), approach=False,
             gripper=gripper, clock=clock, sleep=clock.sleep)

    assert info.value.stage == "precondition"
    assert gripper.check_ready_calls == 1
    assert arm.get_state_calls == 0
    assert arm.joint_follow_calls == []


def test_play_accepts_a_minimal_follow_adapter() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    class MinimalFollow:
        def __init__(self) -> None:
            self.calls: list[tuple[float, float]] = []
            self.stop_calls = 0

        def follow(self, opening_mm, rate_mm_s=0.0) -> None:
            self.calls.append((float(opening_mm), float(rate_mm_s)))

        def stop(self) -> None:
            self.stop_calls += 1

    gripper = MinimalFollow()

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.gripper_frames == 3
    assert gripper.calls == [(10.0, 1000.0), (20.0, 1000.0), (30.0, 1000.0)]
    assert gripper.stop_calls == 0


def test_play_streams_the_interpolated_opening_at_the_stream_rate() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 3
    assert stats.gripper_frames == 3
    assert gripper.follow_calls == [
        (10.0, 1000.0), (20.0, 1000.0), (30.0, 1000.0)]
    assert gripper.check_ready_calls == 1


def test_play_interpolates_non_uniform_gripper_samples() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    samples = [
        GripperSample(0.0, 10.0),
        GripperSample(0.005, 20.0),
        GripperSample(0.02, 30.0),
    ]

    stats = play(
        arm,
        make_trajectory(samples),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.gripper_frames == 3
    assert [call[0] for call in gripper.follow_calls] == pytest.approx(
        [10.0, 20.0 + 10.0 / 3.0, 30.0])
    assert gripper.follow_calls[0][1] == pytest.approx(2000.0)
    assert gripper.follow_calls[1][1] == pytest.approx(2000.0 / 3.0)
    assert gripper.follow_calls[2][1] == pytest.approx(2000.0 / 3.0)


def test_play_accepts_a_channel_with_one_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory([GripperSample(0.005, 42.0)]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.gripper_frames == 3
    assert gripper.follow_calls == [(42.0, 0.0)] * 3


def test_play_scales_the_gripper_track_with_speed() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel()),
        speed=2.0,
        approach=False,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 2
    assert gripper.follow_calls == [(10.0, 2000.0), (30.0, 2000.0)]


def test_play_establishes_the_first_opening_before_approach() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel()),
        approach=True,
        approach_speed=0.4,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert arm.movej_sync_calls == [([0.0, 0.0], 0.4)]
    assert gripper.follow_calls[0] == (10.0, 0.0)
    assert stats.gripper_frames >= 4
    assert arm.call_log[0] == ("follow", 10.0, 0.0)
    assert any(entry[0] == "movej_sync" for entry in arm.call_log)


def test_play_streams_the_gripper_while_the_approach_move_runs() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    release = threading.Event()

    class SlowApproachArm(FakeArm):
        def movej_sync(self, q, speed: float = 1.0) -> None:
            release.wait(timeout=5.0)
            super().movej_sync(q, speed)

    arm = SlowApproachArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    def release_after_five_follows():
        if len(gripper.follow_calls) >= 5:
            release.set()

    gripper.on_follow = release_after_five_follows

    stats = play(
        arm,
        make_trajectory(channel()),
        approach=True,
        approach_speed=0.4,
        settle_s=0.0,
        hold=False,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert release.is_set()
    assert stats.gripper_frames >= 5 + 3
    approach_calls = gripper.follow_calls[:5]
    assert approach_calls == [(10.0, 0.0)] * 5
    assert arm.movej_sync_calls == [([0.0, 0.0], 0.4)]


def test_play_keeps_the_gripper_at_the_last_opening_during_settle() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        settle_s=0.2,
        hold_mode="move",
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.settle_frames == 20
    assert stats.gripper_frames == 23
    assert gripper.follow_calls[3:] == [(30.0, 0.0)] * 20
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_streams_the_gripper_during_event_pauses() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel(), events=[GripperEvent(1, "grasp", 12.5)]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold_mode="move",
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 3
    assert stats.gripper_frames >= 4
    assert (20.0, 0.0) in gripper.follow_calls
    for expected in ((10.0, 1000.0), (20.0, 1000.0), (30.0, 1000.0)):
        assert expected in gripper.follow_calls
    assert gripper.calls[0][0] == "grasp"


def test_play_follow_mode_holds_through_joint_follow_and_skips_movej() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        settle_s=0.2,
        hold_mode="follow",
        hold_s=0.1,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is False
    assert stats.frames == 3
    assert stats.hold_frames == 10
    assert stats.settle_frames == 0
    assert stats.gripper_frames == 13
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []
    assert len(arm.joint_follow_calls) == 13
    for q, dq, _, _ in arm.joint_follow_calls[3:]:
        assert q == pytest.approx([2.0, 2.0])
        assert dq == pytest.approx([0.0, 0.0])
    assert gripper.follow_calls[-10:] == [(30.0, 0.0)] * 10


def test_play_follow_mode_works_without_a_gripper_channel() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(
        arm,
        make_trajectory(),
        rate_hz=100.0,
        approach=False,
        hold_mode="follow",
        hold_s=0.1,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.hold_frames == 10
    assert len(arm.joint_follow_calls) == 13
    assert arm.movej_sync_calls == []


def test_play_defaults_to_follow_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(
        arm,
        make_trajectory(),
        rate_hz=100.0,
        approach=False,
        settle_s=0.2,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.hold_frames == 100
    assert stats.settle_frames == 0
    assert len(arm.joint_follow_calls) == 103
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []


def test_play_follow_mode_hold_disabled() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(
        arm,
        make_trajectory(),
        approach=False,
        hold=False,
        hold_mode="follow",
        hold_s=1.0,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.hold_frames == 0
    assert len(arm.joint_follow_calls) == 3
    assert arm.movej_sync_calls == []


def test_play_follow_mode_zero_duration_skips_the_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(
        arm,
        make_trajectory(),
        approach=False,
        hold_mode="follow",
        hold_s=0.0,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.hold_frames == 0
    assert len(arm.joint_follow_calls) == 3
    assert arm.movej_sync_calls == []


def test_play_follow_mode_holds_until_stop() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()
    base = FakeArm.joint_follow

    def stop_after_five_hold_frames(q, dq, kp, kd):
        base(arm, q, dq, kp, kd)
        if len(arm.joint_follow_calls) == 8:
            stop.set()

    arm.joint_follow = stop_after_five_hold_frames

    stats = play(
        arm,
        make_trajectory(),
        rate_hz=100.0,
        approach=False,
        hold_mode="follow",
        hold_s=None,
        stop_event=stop,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is True
    assert stats.frames == 3
    assert stats.hold_frames == 5
    assert arm.movej_sync_calls == []


def test_play_stop_during_follow_hold_stops_the_gripper_and_skips_movej() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    stop = threading.Event()

    def stop_after_six_follow_calls():
        if len(gripper.follow_calls) == 6:
            stop.set()

    gripper.on_follow = stop_after_six_follow_calls

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        hold_mode="follow",
        hold_s=None,
        gripper=gripper,
        stop_event=stop,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is True
    assert stats.frames == 3
    assert stats.hold_frames == 3
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []


def test_play_stop_during_settle_stops_the_gripper_stream() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    stop = threading.Event()

    def stop_after_five_settle_follows():
        if len(gripper.follow_calls) == 3 + 5:
            stop.set()

    gripper.on_follow = stop_after_five_settle_follows

    stats = play(
        arm,
        make_trajectory(channel()),
        rate_hz=100.0,
        approach=False,
        settle_s=0.5,
        hold_mode="move",
        gripper=gripper,
        stop_event=stop,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is True
    assert stats.frames == 3
    assert stats.settle_frames == 5
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_interrupt_during_stream_in_follow_mode_still_holds() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()
    base = FakeArm.joint_follow

    def stop_after_two_frames(q, dq, kp, kd):
        base(arm, q, dq, kp, kd)
        if len(arm.joint_follow_calls) == 2:
            stop.set()

    arm.joint_follow = stop_after_two_frames

    stats = play(
        arm,
        make_trajectory(),
        rate_hz=100.0,
        approach=False,
        hold_mode="follow",
        hold_s=1.0,
        stop_event=stop,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is True
    assert stats.frames == 2
    assert stats.hold_frames == 0
    assert arm.movej_sync_calls == [([1.0, 1.0], 0.3)]


def test_play_follow_failure_in_stream_is_structured_and_stops() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("bus timeout")
    gripper.follow_error = error

    with pytest.raises(PlaybackError, match="bus timeout") as info:
        play(arm, make_trajectory(channel()), approach=False, settle_s=0.0,
             gripper=gripper, clock=clock, sleep=clock.sleep)

    assert info.value.stage == "stream"
    assert info.value.cause is error
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []


def test_play_follow_failure_in_settle_reports_the_stage() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("late failure")

    def fail_on_fourth_call():
        if len(gripper.follow_calls) == 4:
            gripper.follow_error = error

    gripper.on_follow = fail_on_fourth_call

    with pytest.raises(PlaybackError, match="late failure") as info:
        play(arm, make_trajectory(channel()), approach=False, settle_s=0.2,
             hold_mode="move", gripper=gripper, clock=clock,
             sleep=clock.sleep)

    assert info.value.stage == "settle"
    assert info.value.cause is error
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []


def test_play_follow_failure_in_follow_hold_reports_the_stage() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("hold failure")

    def fail_on_fourth_call():
        if len(gripper.follow_calls) == 4:
            gripper.follow_error = error

    gripper.on_follow = fail_on_fourth_call

    with pytest.raises(PlaybackError, match="hold failure") as info:
        play(arm, make_trajectory(channel()), approach=False,
             hold_mode="follow", hold_s=0.2, gripper=gripper,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "hold"
    assert info.value.cause is error
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []


def test_play_arm_follow_failure_in_follow_hold_reports_the_stage() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    error = RuntimeError("servo bus timeout")
    base = arm.joint_follow

    def fail_on_hold_frame(q, dq, kp, kd):
        if len(arm.joint_follow_calls) == 3:  # after the three stream ticks
            raise error
        base(q, dq, kp, kd)

    arm.joint_follow = fail_on_hold_frame

    with pytest.raises(PlaybackError, match="servo bus timeout") as info:
        play(arm, make_trajectory(), approach=False, hold_mode="follow",
             hold_s=0.2, clock=clock, sleep=clock.sleep)

    assert info.value.stage == "hold"
    assert info.value.cause is error
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []


def test_play_arm_follow_failure_in_settle_reports_the_stage() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    error = RuntimeError("settle bus timeout")
    base = arm.joint_follow

    def fail_on_settle_frame(q, dq, kp, kd):
        if len(arm.joint_follow_calls) == 3:  # after the three stream ticks
            raise error
        base(q, dq, kp, kd)

    arm.joint_follow = fail_on_settle_frame

    with pytest.raises(PlaybackError, match="settle bus timeout") as info:
        play(arm, make_trajectory(), approach=False, settle_s=0.2,
             hold_mode="move", clock=clock, sleep=clock.sleep)

    assert info.value.stage == "settle"
    assert info.value.cause is error
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []


def test_play_follow_failure_in_approach_reports_the_stage() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("not calibrated")
    gripper.follow_error = error

    with pytest.raises(PlaybackError, match="not calibrated") as info:
        play(arm, make_trajectory(channel()), approach=True, gripper=gripper,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "approach"
    assert info.value.cause is error
    assert gripper.stop_calls == 1
    assert arm.joint_follow_calls == []
    assert arm.movej_sync_calls == []


def test_play_approach_arm_failure_with_channel_is_structured() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    error = RuntimeError("approach bus lost")
    arm.movej_error = error
    gripper = FakeGripper(arm)

    with pytest.raises(PlaybackError, match="approach bus lost") as info:
        play(arm, make_trajectory(channel()), approach=True, hold=False,
             gripper=gripper, clock=clock, sleep=clock.sleep)

    assert info.value.stage == "approach"
    assert info.value.cause is error
    assert gripper.stop_calls == 1


def test_play_combined_event_trajectory_requires_both_hook_sets() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory(
        channel(), events=[GripperEvent(1, "grasp", 5.0)])

    class FollowOnly:
        def follow(self, opening_mm, rate_mm_s=0.0):
            pass

        def stop(self):
            pass

    with pytest.raises(PlaybackError, match=r"grasp\(\)"):
        play(arm, trajectory, approach=False, gripper=FollowOnly(),
             clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_motion_only_trajectory_does_not_follow_the_gripper() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    play(arm, make_trajectory(), approach=False, settle_s=0.0,
         gripper=gripper, clock=clock, sleep=clock.sleep)

    assert gripper.follow_calls == []
    assert gripper.check_ready_calls == 0


@pytest.mark.parametrize("mode", ["hold", "settle", "MOVE", ""])
def test_play_rejects_an_unknown_hold_mode(mode) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError, match="hold_mode"):
        play(arm, make_trajectory(), hold_mode=mode,
             clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


@pytest.mark.parametrize("hold_s", [-0.1, float("nan"), float("inf")])
def test_play_rejects_a_bad_hold_duration(hold_s) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError, match="hold_s"):
        play(arm, make_trajectory(), hold_mode="follow", hold_s=hold_s,
             clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []
