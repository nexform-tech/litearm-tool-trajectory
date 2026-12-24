import threading

import pytest

from litearm_tool_trajectory.playback import PlaybackError, play
from litearm_tool_trajectory.trajectory import GripperEvent, Sample, Trajectory

from _fakes import FakeArm, FakeClock, FakeGripper


def make_trajectory(events=()) -> Trajectory:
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
    )


def is_hold_at(q, call) -> bool:
    return (call[0] == pytest.approx(q)
            and call[1] == pytest.approx([0.0, 0.0]))


def test_play_without_gripper_refuses_event_trajectory() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(PlaybackError) as info:
        play(arm, make_trajectory([GripperEvent(1, "grasp", 10.0)]),
             approach=False, clock=clock, sleep=clock.sleep)

    exc = info.value
    assert exc.stage == "precondition"
    assert exc.event_total == 1
    assert exc.sample_total == 3
    assert arm.get_state_calls == 0
    assert arm.enable_calls == 0
    assert arm.joint_follow_calls == []


def test_play_refuses_unready_gripper_before_motion() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    gripper.ready = False

    with pytest.raises(PlaybackError) as info:
        play(arm, make_trajectory([GripperEvent(1, "grasp", 10.0)]),
             approach=False, gripper=gripper,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "precondition"
    assert gripper.check_ready_calls == 1
    assert arm.get_state_calls == 0
    assert arm.enable_calls == 0
    assert arm.joint_follow_calls == []


def test_play_wraps_gripper_readiness_failure() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("calibration missing")
    gripper.ready_error = error

    with pytest.raises(PlaybackError, match="calibration missing") as info:
        play(arm, make_trajectory([GripperEvent(0, "release")]),
             approach=False, gripper=gripper,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "precondition"
    assert info.value.cause is error
    assert arm.joint_follow_calls == []


def test_play_requires_stop_on_the_gripper_adapter() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    class NoStopGripper:
        def grasp(self, force_n):
            pass

        def release(self):
            pass

    with pytest.raises(PlaybackError, match=r"stop\(\)"):
        play(arm, make_trajectory([GripperEvent(0, "release")]),
             approach=False, gripper=NoStopGripper(),
             clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_holds_current_pose_while_grasping() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory([GripperEvent(1, "grasp", 12.5)]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        hold_mode="move",
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 3
    assert stats.interrupted is False
    assert arm.joint_follow_calls[0][0] == pytest.approx([0.0, 0.0])
    assert is_hold_at([1.0, 1.0], arm.joint_follow_calls[1])

    # The first hold frame is sent before the action starts.
    assert gripper.calls[0] == ("grasp", 12.5, 2)

    # The action completes before the arm resumes the sample-1 frame.
    normal_index = next(
        i for i, call in enumerate(arm.joint_follow_calls)
        if i >= 2
        and call[0] == pytest.approx([1.0, 1.0])
        and call[1] == pytest.approx([4.0, 4.0])
    )
    assert all(is_hold_at([1.0, 1.0], call)
               for call in arm.joint_follow_calls[1:normal_index])
    assert arm.joint_follow_calls[normal_index + 1][0] == pytest.approx(
        [2.0, 2.0])
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_fires_adjacent_events_in_order() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    play(
        arm,
        make_trajectory([
            GripperEvent(1, "grasp", 6.0),
            GripperEvent(2, "release"),
        ]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert [(c[0], c[1]) for c in gripper.calls] == [
        ("grasp", 6.0), ("release", None)]


def test_play_fires_multiple_events_at_the_same_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    play(
        arm,
        make_trajectory([
            GripperEvent(1, "grasp", 4.0),
            GripperEvent(1, "release"),
        ]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert [c[0] for c in gripper.calls] == ["grasp", "release"]


def test_play_fires_events_on_every_loop() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory([GripperEvent(1, "grasp", 8.0)]),
        rate_hz=100.0,
        approach=False,
        loops=2,
        settle_s=0.0,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 6
    assert [c[0] for c in gripper.calls] == ["grasp", "grasp"]


def test_play_fires_an_event_at_the_last_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory([GripperEvent(2, "release")]),
        rate_hz=100.0,
        speed=2.0,
        approach=False,
        settle_s=0.0,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 2
    assert [c[0] for c in gripper.calls] == ["release"]


def test_play_failed_grasp_aborts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    error = RuntimeError("no contact")
    gripper.grasp_error = error

    with pytest.raises(PlaybackError) as info:
        play(
            arm,
            make_trajectory([GripperEvent(1, "grasp", 12.5)]),
            approach=False,
            settle_s=0.0,
            gripper=gripper,
            clock=clock,
            sleep=clock.sleep,
        )

    exc = info.value
    assert exc.stage == "event"
    assert exc.event_index == 1
    assert exc.event_total == 1
    assert exc.action == "grasp"
    assert exc.force_n == 12.5
    assert exc.sample_index == 1
    assert exc.sample_total == 3
    assert exc.cause is error
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []
    assert arm.movej_calls == []


def test_play_gripper_timeout_stops_action_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    gripper.blocking = True

    with pytest.raises(PlaybackError, match="timed out") as info:
        play(
            arm,
            make_trajectory([GripperEvent(1, "grasp", 10.0)]),
            rate_hz=10.0,
            approach=False,
            settle_s=0.0,
            gripper=gripper,
            gripper_timeout_s=0.35,
            clock=clock,
            sleep=clock.sleep,
        )

    assert info.value.stage == "event"
    assert info.value.action == "grasp"
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == []


def test_play_stop_during_event_stops_gripper_and_holds() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    stop = threading.Event()
    gripper.blocking = True
    gripper.on_call = stop.set

    stats = play(
        arm,
        make_trajectory([GripperEvent(1, "grasp", 10.0)]),
        rate_hz=100.0,
        approach=False,
        settle_s=0.0,
        gripper=gripper,
        stop_event=stop,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.interrupted is True
    assert stats.frames == 1
    assert stats.settle_frames == 0
    assert gripper.stop_calls == 1
    assert arm.movej_sync_calls == [([1.0, 1.0], 0.3)]


def test_play_arm_fault_during_event_aborts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)
    gripper.on_call = arm.fault

    with pytest.raises(PlaybackError, match="faulted") as info:
        play(
            arm,
            make_trajectory([GripperEvent(1, "release")]),
            approach=False,
            settle_s=0.0,
            gripper=gripper,
            fault_check_every=1,
            clock=clock,
            sleep=clock.sleep,
        )

    assert info.value.stage == "event"
    assert info.value.action == "release"
    assert arm.movej_sync_calls == []


def test_play_motion_only_trajectory_ignores_gripper() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    gripper = FakeGripper(arm)

    stats = play(
        arm,
        make_trajectory(),
        approach=False,
        settle_s=0.0,
        gripper=gripper,
        clock=clock,
        sleep=clock.sleep,
    )

    assert stats.frames == 3
    assert gripper.calls == []
    assert gripper.check_ready_calls == 0
    assert gripper.stop_calls == 0


def test_play_rejects_non_positive_gripper_timeout() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError, match="gripper_timeout_s"):
        play(arm, make_trajectory(), gripper_timeout_s=0.0,
             clock=clock, sleep=clock.sleep)

    assert arm.get_state_calls == 0
