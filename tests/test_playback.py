import threading

import pytest

from litearm_tool_trajectory.playback import PlaybackError, play
from litearm_tool_trajectory.trajectory import Sample, Trajectory

from _fakes import FakeArm, FakeClock


def make_trajectory() -> Trajectory:
    return Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.01, (1.0, 1.0), (2.0, 2.0)),
            Sample(0.02, (2.0, 2.0), (4.0, 4.0)),
        ],
        n_joints=2,
        source="zero_g",
        rate_hz=100.0,
    )


def test_play_streams_joint_follow_at_100hz_and_holds() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=False)
    trajectory = make_trajectory()

    stats = play(
        arm, trajectory, rate_hz=100.0, approach=False, settle_s=0.0,
        hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.interrupted is False
    assert stats.late_ticks == 0
    assert stats.frames == 3
    assert stats.settle_frames == 0
    assert arm.enable_calls == 1
    assert len(arm.joint_follow_calls) == 3

    q0, dq0, kp0, kd0 = arm.joint_follow_calls[0]
    assert q0 == pytest.approx([0.0, 0.0])
    assert dq0 == pytest.approx([0.0, 0.0])
    assert kp0 == pytest.approx([30.0, 30.0])
    assert kd0 == pytest.approx([1.0, 1.0])

    q1, dq1, _, _ = arm.joint_follow_calls[1]
    assert q1 == pytest.approx([1.0, 1.0])
    assert dq1 == pytest.approx([2.0, 2.0])

    q2, dq2, _, _ = arm.joint_follow_calls[2]
    assert q2 == pytest.approx([2.0, 2.0])
    assert dq2 == pytest.approx([4.0, 4.0])

    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_speed_scales_time_and_velocity() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory()

    stats = play(
        arm, trajectory, rate_hz=100.0, speed=2.0, approach=False,
        hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.frames == 2
    assert arm.joint_follow_calls[0][0] == pytest.approx([0.0, 0.0])
    assert arm.joint_follow_calls[1][0] == pytest.approx([2.0, 2.0])
    assert arm.joint_follow_calls[1][1] == pytest.approx([8.0, 8.0])
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_approaches_first_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory()

    play(arm, trajectory, rate_hz=100.0, approach=True, approach_speed=0.4,
         hold_mode="move", clock=clock, sleep=clock.sleep)

    assert arm.movej_sync_calls[0] == ([0.0, 0.0], 0.4)
    assert arm.movej_sync_calls[-1] == ([2.0, 2.0], 0.3)


def test_play_custom_gains_are_expanded() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory()

    play(arm, trajectory, rate_hz=100.0, approach=False, kp=50.0, kd=[2.0, 3.0],
         clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls[0][2] == pytest.approx([50.0, 50.0])
    assert arm.joint_follow_calls[0][3] == pytest.approx([2.0, 3.0])


def test_play_broadcasts_single_value_gain_sequence() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    play(arm, make_trajectory(), rate_hz=100.0, approach=False,
         kp=[30.0], kd=[1.0], clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls[0][2] == pytest.approx([30.0, 30.0])
    assert arm.joint_follow_calls[0][3] == pytest.approx([1.0, 1.0])


@pytest.mark.parametrize("bad", [False, True, "30"])
def test_play_rejects_bool_and_string_gains(bad) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError):
        play(arm, make_trajectory(), rate_hz=100.0, approach=False,
             kp=bad, clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_rejects_joint_count_mismatch() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=3, enabled=True)

    with pytest.raises(PlaybackError):
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_rejects_faulted_arm() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    arm.faulted = True

    with pytest.raises(PlaybackError, match="faulted"):
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep)

    assert arm.joint_follow_calls == []


def test_play_stop_event_interrupts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()
    stop.set()

    stats = play(
        arm, make_trajectory(), rate_hz=100.0, approach=False,
        stop_event=stop, clock=clock, sleep=clock.sleep)

    assert stats.interrupted is True
    assert stats.frames == 0
    assert arm.joint_follow_calls == []
    assert arm.movej_sync_calls == []


def test_play_loops_restart_from_the_first_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(
        arm, make_trajectory(), rate_hz=100.0, approach=False, loops=2,
        clock=clock, sleep=clock.sleep)

    assert stats.frames == 6
    assert arm.joint_follow_calls[3][0] == pytest.approx([0.0, 0.0])


def test_play_rejects_rate_below_watchdog() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError, match="at least 10"):
        play(arm, make_trajectory(), rate_hz=5.0, clock=clock,
             sleep=clock.sleep)

    assert arm.get_state_calls == 0
    assert arm.enable_calls == 0


def test_play_stop_event_before_start_has_no_motion() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=False)
    stop = threading.Event()
    stop.set()

    stats = play(arm, make_trajectory(), approach=True, stop_event=stop,
                 clock=clock, sleep=clock.sleep)

    assert stats.interrupted is True
    assert stats.frames == 0
    assert arm.enable_calls == 0
    assert arm.joint_follow_calls == []
    assert arm.movej_sync_calls == []


def test_play_approach_failure_still_disables_when_requested() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=False)
    arm.movej_error = RuntimeError("approach rejected")

    with pytest.raises(PlaybackError, match="approach rejected") as info:
        play(arm, make_trajectory(), approach=True, disable_after=True,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "approach"
    assert info.value.cause is arm.movej_error
    assert arm.enable_calls == 1
    assert arm.disable_calls == 1
    assert arm.enabled is False


def test_play_stream_arm_failure_is_structured() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    error = RuntimeError("stream bus lost")
    arm.joint_follow_error = error

    with pytest.raises(PlaybackError, match="stream bus lost") as info:
        play(arm, make_trajectory(), approach=False,
             clock=clock, sleep=clock.sleep)

    assert info.value.stage == "stream"
    assert info.value.cause is error
    assert arm.movej_sync_calls == []


def test_play_applies_mounting_gravity() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    play(arm, make_trajectory(), rate_hz=100.0, approach=False,
         gravity=(0.0, -9.81, 0.0), clock=clock, sleep=clock.sleep)

    assert arm.gravity_calls == [(0.0, -9.81, 0.0)]


def test_play_interrupt_during_first_tick_still_holds() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    arm.joint_follow_error = KeyboardInterrupt()

    stats = play(arm, make_trajectory(), approach=False,
                 clock=clock, sleep=clock.sleep)

    assert stats.interrupted is True
    assert stats.frames == 0
    assert arm.movej_sync_calls == [([0.0, 0.0], 0.3)]


def test_play_settles_at_last_target_before_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(arm, make_trajectory(), rate_hz=100.0, approach=False,
                 hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.interrupted is False
    assert stats.frames == 3
    assert stats.late_ticks == 0
    assert stats.settle_frames == 20
    assert len(arm.joint_follow_calls) == 23

    for q, dq, kp, kd in arm.joint_follow_calls[3:]:
        assert q == pytest.approx([2.0, 2.0])
        assert dq == pytest.approx([0.0, 0.0])
        assert kp == pytest.approx([30.0, 30.0])
        assert kd == pytest.approx([1.0, 1.0])

    assert arm.joint_follow_calls[-1] == arm.joint_follow_calls[3]
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]

    # Every settle frame precedes the hold move.
    assert arm.call_log[-1] == ("movej_sync", [2.0, 2.0], 0.3)
    settle_log = arm.call_log[-21:-1]
    assert len(settle_log) == 20
    assert all(entry[0] == "joint_follow" for entry in settle_log)


def test_play_settle_zero_disables() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(arm, make_trajectory(), rate_hz=100.0, approach=False,
                 settle_s=0.0, hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.settle_frames == 0
    assert len(arm.joint_follow_calls) == 3
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_settle_requires_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    stats = play(arm, make_trajectory(), rate_hz=100.0, approach=False,
                 hold=False, hold_mode="move", clock=clock, sleep=clock.sleep)

    assert stats.settle_frames == 0
    assert len(arm.joint_follow_calls) == 3
    assert arm.movej_sync_calls == []


def test_play_settle_is_skipped_when_interrupted() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()

    def interrupt_after_second_frame(q, dq, kp, kd):
        FakeArm.joint_follow(arm, q, dq, kp, kd)
        if len(arm.joint_follow_calls) == 2:
            stop.set()

    arm.joint_follow = interrupt_after_second_frame

    stats = play(arm, make_trajectory(), rate_hz=100.0, approach=False,
                 hold_mode="move", stop_event=stop, clock=clock,
                 sleep=clock.sleep)

    assert stats.interrupted is True
    assert stats.frames == 2
    assert stats.settle_frames == 0
    assert len(arm.joint_follow_calls) == 2
    assert arm.movej_sync_calls == [([1.0, 1.0], 0.3)]


def test_play_stop_during_settle_exits_promptly_and_holds() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()

    def stop_after_five_settle_frames(q, dq, kp, kd):
        FakeArm.joint_follow(arm, q, dq, kp, kd)
        if len(arm.joint_follow_calls) == 8:
            stop.set()

    arm.joint_follow = stop_after_five_settle_frames

    stats = play(arm, make_trajectory(), rate_hz=100.0, approach=False,
                 hold_mode="move", stop_event=stop, clock=clock,
                 sleep=clock.sleep)

    assert stats.interrupted is True
    assert stats.frames == 3
    assert stats.settle_frames == 5
    assert len(arm.joint_follow_calls) == 8
    assert arm.movej_sync_calls == [([2.0, 2.0], 0.3)]


def test_play_settle_fault_check_aborts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    def fault_after_five_settle_frames(q, dq, kp, kd):
        FakeArm.joint_follow(arm, q, dq, kp, kd)
        if len(arm.joint_follow_calls) == 8:
            arm.fault()

    arm.joint_follow = fault_after_five_settle_frames

    with pytest.raises(PlaybackError, match="faulted") as info:
        play(arm, make_trajectory(), rate_hz=100.0, approach=False,
             hold_mode="move", clock=clock, sleep=clock.sleep,
             fault_check_every=5)

    assert info.value.stage == "settle"
    assert arm.movej_sync_calls == []


def test_play_rejects_negative_settle() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    with pytest.raises(ValueError, match="settle_s"):
        play(arm, make_trajectory(), settle_s=-0.1,
             clock=clock, sleep=clock.sleep)

    assert arm.get_state_calls == 0
