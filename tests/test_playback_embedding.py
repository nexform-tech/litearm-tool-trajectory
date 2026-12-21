"""Playback progress, structured errors and timeout tolerance."""

import threading
from types import SimpleNamespace

import pytest

from litearm_tool_trajectory.playback import (
    PlaybackError,
    PlaybackProgress,
    play,
)
from litearm_tool_trajectory.trajectory import Sample, Trajectory

from _fakes import FakeArm, FakeClock


class TransportError(Exception):
    """Named like the SDK error so playback re-raises it unwrapped."""


class MotionTimeoutError(Exception):
    """Named like the SDK arrival timeout."""


class CommandRejectedError(Exception):
    """Any other SDK failure should be wrapped into PlaybackError."""


def make_trajectory(samples=None, n_joints: int = 2) -> Trajectory:
    if samples is None:
        samples = [
            (0.0, [0.0] * n_joints, [0.0] * n_joints),
            (0.1, [1.0] * n_joints, [2.0] * n_joints),
        ]
    return Trajectory(
        samples=[Sample(t, tuple(q), tuple(dq)) for t, q, dq in samples],
        n_joints=n_joints,
        rate_hz=100.0,
    )


def test_progress_frames_cover_approach_stream_and_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory([
        (0.0, [0.0, 0.0], [0.0, 0.0]),
        (0.05, [0.1, 0.0], [0.0, 0.0]),
        (0.10, [0.2, 0.0], [0.0, 0.0]),
        (0.15, [0.3, 0.0], [0.0, 0.0]),
        (0.20, [0.4, 0.0], [0.0, 0.0]),
        (0.24, [0.48, 0.0], [0.0, 0.0]),
    ])
    progress: list[PlaybackProgress] = []
    events: list[str] = []
    arm.sync_hook = lambda a, q, speed: events.append("sync") or None

    def on_progress(p: PlaybackProgress) -> None:
        progress.append(p)
        events.append(p.phase)

    stats = play(arm, trajectory, clock=clock, sleep=clock.sleep,
                 on_progress=on_progress)

    assert stats.frames == 25
    assert events[0] == "approach" and events[1] == "sync"
    assert progress[0].phase == "approach"
    assert progress[-1].phase == "hold"
    stream = [p for p in progress if p.phase == "stream"]
    # first tick + every 10 ticks + last tick (25 ticks) => 4 frames
    assert len(stream) == 4
    assert [p.elapsed_ms for p in stream] == [0, 90, 190, 240]
    assert [p.sample_index for p in stream] == [1, 2, 4, 6]
    for p in progress:
        assert p.sample_total == 6
        assert p.duration_ms == 240
        assert 1 <= p.sample_index <= 6
        assert 0 <= p.elapsed_ms <= 240
    assert progress[0].sample_index == 1 and progress[0].elapsed_ms == 0
    assert progress[-1].sample_index == 6
    assert progress[-1].elapsed_ms == 240


def test_late_ticks_are_counted_when_clock_overruns() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=1, enabled=True)
    trajectory = make_trajectory(
        [(0.0, [0.0], [0.0]), (0.05, [1.0], [0.0])], n_joints=1)

    def follow(_arm, idx, q, dq):
        clock.now += 0.03  # each tick takes 30 ms >> 10 ms period

    arm.follow_hook = follow
    stats = play(arm, trajectory, approach=False, clock=clock,
                 sleep=lambda _dt: None)
    assert stats.frames == 6
    assert stats.late_ticks == 6


def test_approach_timeout_tolerates_small_steady_residual() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.4, -0.2], enabled=True, faulted=False)
    trajectory = make_trajectory([
        (0.0, [0.5, -0.2], [0.0, 0.0]),
        (0.02, [0.5, -0.2], [0.0, 0.0]),
    ])

    def sync(_arm, q, speed):
        state.q = [0.55, -0.2]  # residual 0.05 rad <= 0.10
        raise MotionTimeoutError("not in place")

    arm.sync_hook = sync
    stats = play(arm, trajectory, clock=clock, sleep=clock.sleep,
                 get_state=lambda: state)

    assert stats.frames == 3
    assert stats.interrupted is False
    expected_budget = max(1.5, 0.1 / (0.5 * 1.75) + 1.5)
    assert arm.sync_timeout_seen == [pytest.approx(expected_budget)]
    assert arm.move_timeout == 15.0
    assert arm.joint_follow_calls, "tolerance must continue streaming"
    assert arm.movej_calls, "normal completion must send the hold move"


def test_approach_timeout_far_from_start_aborts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.0, 0.0], enabled=True, faulted=False)

    def sync(_arm, q, speed):
        state.q = [0.11, 0.0]  # residual 0.11 > 0.10
        raise MotionTimeoutError("not in place")

    arm.sync_hook = sync
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             get_state=lambda: state)
    err = exc.value
    assert err.stage == "approach"
    assert err.sample_index == 1
    assert err.sample_total == 2
    assert err.elapsed_ms == 0
    assert isinstance(err.cause, MotionTimeoutError)
    assert arm.joint_follow_calls == []
    assert arm.movej_calls == []
    assert arm.move_timeout == 15.0


def test_approach_without_state_uses_conservative_budget() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    trajectory = make_trajectory([
        (0.0, [0.5, 0.0], [0.0, 0.0]),
        (0.02, [0.5, 0.0], [0.0, 0.0]),
    ])
    play(arm, trajectory, clock=clock, sleep=clock.sleep,
         get_state=lambda: None)
    expected = max(1.5, (0.5 + 3.141592653589793) / (0.5 * 1.75) + 1.5)
    assert arm.sync_timeout_seen == [pytest.approx(expected)]
    assert arm.move_timeout == 15.0


def test_approach_timeout_rejected_when_state_disabled() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.0, 0.0], enabled=False, faulted=False,
                            fault_detail="")

    def sync(_arm, q, speed):
        raise MotionTimeoutError("not in place")

    arm.sync_hook = sync
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             get_state=lambda: state)
    assert exc.value.stage == "approach"
    assert arm.movej_calls == []


def test_faulted_initial_state_is_a_precondition_error() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.0, 0.0], enabled=True, faulted=True,
                            fault_detail="FAULT")
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             get_state=lambda: state)
    assert exc.value.stage == "precondition"
    assert "faulted" in str(exc.value)


def test_approach_transport_error_propagates_and_other_errors_wrap() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    def lost(_arm, q, speed):
        raise TransportError("link down")

    arm.sync_hook = lost
    with pytest.raises(TransportError):
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep)
    assert arm.move_timeout == 15.0
    assert arm.movej_calls == []

    arm2 = FakeArm(clock, n=2, enabled=True)

    def rejected(_arm, q, speed):
        raise CommandRejectedError("rejected")

    arm2.sync_hook = rejected
    with pytest.raises(PlaybackError) as exc:
        play(arm2, make_trajectory(), clock=clock, sleep=clock.sleep)
    err = exc.value
    assert err.stage == "approach"
    assert isinstance(err.cause, CommandRejectedError)
    assert err.sample_index == 1 and err.sample_total == 2
    assert arm2.movej_calls == []


def test_stop_before_approach_makes_no_motion_at_all() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()
    stop.set()
    progress: list[PlaybackProgress] = []
    stats = play(arm, make_trajectory(), stop_event=stop,
                 on_progress=progress.append, clock=clock, sleep=clock.sleep)
    assert stats.interrupted is True
    assert stats.frames == 0
    assert arm.movej_sync_calls == [] and arm.joint_follow_calls == []
    assert arm.movej_calls == []
    assert progress == []


def test_hold_targets_latest_measured_q_with_bounded_timeout() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.7, -0.3], enabled=True, faulted=False)
    progress: list[PlaybackProgress] = []

    def follow(_arm, idx, q, dq):
        state.q = [0.7, -0.3]

    arm.follow_hook = follow
    stats = play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
                 get_state=lambda: state, on_progress=progress.append)
    assert stats.frames == 11
    assert len(arm.movej_calls) == 1
    q, speed = arm.movej_calls[0]
    assert q == pytest.approx([0.7, -0.3])
    assert speed == 0.3
    assert arm.hold_timeout_seen == [pytest.approx(2.0)]
    assert arm.move_timeout == 15.0
    hold_progress = [p for p in progress if p.phase == "hold"]
    assert len(hold_progress) == 1
    assert hold_progress[0].sample_index == 2
    assert hold_progress[0].elapsed_ms == 100


def test_hold_timeout_tolerated_when_stationary_close() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.2, 0.1], enabled=True, faulted=False)

    def hold(_arm, q, speed):
        state.q = [0.23, 0.1]  # residual 0.03 <= 0.10
        raise MotionTimeoutError("not in place")

    arm.hold_hook = hold
    stats = play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
                 get_state=lambda: state)
    assert stats.frames == 11
    assert arm.move_timeout == 15.0


@pytest.mark.parametrize("case", ["far", "faulted"])
def test_hold_timeout_far_or_faulted_raises_hold_error(case: str) -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.2, 0.1], enabled=True, faulted=False)

    def hold(_arm, q, speed):
        if case == "far":
            state.q = [0.4, 0.1]
        else:
            state.faulted = True
        raise MotionTimeoutError("not in place")

    arm.hold_hook = hold
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             get_state=lambda: state)
    err = exc.value
    assert err.stage == "hold"
    assert err.sample_index == 2 and err.sample_total == 2
    assert err.elapsed_ms == 100
    assert isinstance(err.cause, MotionTimeoutError)
    assert arm.move_timeout == 15.0


def test_hold_non_timeout_error_wraps_and_transport_propagates() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    def reject(_arm, q, speed):
        raise CommandRejectedError("rejected")

    arm.hold_hook = reject
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep)
    assert exc.value.stage == "hold"
    assert isinstance(exc.value.cause, CommandRejectedError)
    assert arm.move_timeout == 15.0

    arm2 = FakeArm(clock, n=2, enabled=True)

    def lost(_arm, q, speed):
        raise TransportError("down")

    arm2.hold_hook = lost
    with pytest.raises(TransportError):
        play(arm2, make_trajectory(), clock=clock, sleep=clock.sleep)
    assert arm2.move_timeout == 15.0


def test_stream_error_skips_hold_and_reports_progress_failure() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    progress: list[PlaybackProgress] = []

    def follow(_arm, idx, q, dq):
        if idx == 3:
            raise MotionTimeoutError("stream failed")

    arm.follow_hook = follow
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             on_progress=progress.append)
    err = exc.value
    assert err.stage == "stream"
    assert 1 <= err.sample_index <= 2
    assert err.sample_total == 2
    assert isinstance(err.cause, MotionTimeoutError)
    assert "1/2" in str(err) or "2/2" in str(err)
    assert arm.movej_calls == [], "no hold after a stream failure"
    assert not any(p.phase == "hold" for p in progress)


def test_stream_transport_error_propagates_unwrapped() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    def follow(_arm, idx, q, dq):
        raise TransportError("link down")

    arm.follow_hook = follow
    with pytest.raises(TransportError):
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep)
    assert arm.movej_calls == []


def test_fault_during_stream_aborts_without_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.0, 0.0], enabled=True, faulted=False,
                            fault_detail="J4 overcurrent")

    def follow(_arm, idx, q, dq):
        if idx == 10:
            state.faulted = True

    arm.follow_hook = follow
    with pytest.raises(PlaybackError) as exc:
        play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
             get_state=lambda: state)
    err = exc.value
    assert err.stage == "stream"
    assert err.sample_index == 1
    assert err.sample_total == 2
    assert "faulted" in str(err)
    assert "J4 overcurrent" in str(err)
    assert err.elapsed_ms == 90
    assert arm.movej_calls == []


def test_stop_mid_stream_breaks_promptly_and_sends_hold() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    stop = threading.Event()
    trajectory = make_trajectory([
        (0.0, [0.0, 0.0], [0.0, 0.0]),
        (1.0, [1.0, 1.0], [0.0, 0.0]),
    ])
    progress: list[PlaybackProgress] = []

    def follow(_arm, idx, q, dq):
        if idx == 5:
            stop.set()

    arm.follow_hook = follow
    stats = play(arm, trajectory, stop_event=stop, clock=clock,
                 sleep=clock.sleep, on_progress=progress.append)
    assert stats.frames == 5
    assert stats.interrupted is True
    assert len(arm.movej_calls) == 1, "stop must hold to take over the servo loop"
    assert progress[-1].phase == "hold"


def test_get_state_injection_avoids_arm_state_reads() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)
    state = SimpleNamespace(q=[0.0, 0.0], enabled=True, faulted=False)
    play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
         get_state=lambda: state)
    assert arm.get_state_calls == 0


def test_progress_callback_error_does_not_abort_playback() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    def boom(_progress):
        raise RuntimeError("progress failed")

    stats = play(arm, make_trajectory(), clock=clock, sleep=clock.sleep,
                 on_progress=boom)
    assert stats.frames == 11
    assert stats.interrupted is False
