import threading

import pytest

from litearm_tool_trajectory.mounting import MountingError
from litearm_tool_trajectory.recording import RecordingError, record
from litearm_tool_trajectory.trajectory import GripperSample

from _fakes import FakeArm, FakeClock


def test_record_zero_g_at_100hz() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    trajectory = record(
        arm, rate_hz=100.0, duration=0.06, clock=clock, sleep=clock.sleep)

    assert trajectory.n_joints == 2
    assert trajectory.source == "zero_g"
    assert trajectory.rate_hz == 100.0
    assert trajectory.firmware == "LitearmFake1.0"
    assert len(trajectory.samples) == 6
    assert [s.t for s in trajectory.samples] == pytest.approx(
        [0.0, 0.01, 0.02, 0.03, 0.04, 0.05])
    assert all(len(s.q) == 2 and len(s.dq) == 2 for s in trajectory.samples)
    assert arm.enable_calls == 1
    assert arm.zero_g_enter == 1
    assert arm.zero_g_exit == 1
    assert arm.disable_calls == 0


def test_record_plain_stream_does_not_touch_enable_or_zero_g() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    trajectory = record(
        arm, rate_hz=100.0, duration=0.03, zero_g=False,
        clock=clock, sleep=clock.sleep)

    assert trajectory.source == "stream"
    assert len(trajectory.samples) >= 2
    assert arm.enable_calls == 0
    assert arm.zero_g_enter == 0


def test_record_returns_partial_trajectory_on_keyboard_interrupt() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    arm.interrupt_at = 3  # one sample is taken, the second read is interrupted

    trajectory = record(arm, rate_hz=100.0, clock=clock, sleep=clock.sleep)

    assert len(trajectory.samples) == 1
    assert arm.zero_g_exit == 1


def test_record_disable_after_restores_disabled_arm() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=False)

    record(arm, rate_hz=100.0, duration=0.03, clock=clock, sleep=clock.sleep,
           disable_after=True)

    assert arm.enable_calls == 1
    assert arm.disable_calls == 1
    assert arm.enabled is False


def test_record_disable_after_keeps_originally_enabled_arm() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=True)

    record(arm, rate_hz=100.0, duration=0.03, clock=clock, sleep=clock.sleep,
           disable_after=True)

    assert arm.enable_calls == 0
    assert arm.disable_calls == 0
    assert arm.enabled is True


def test_record_stop_event_without_samples_raises() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    stop = threading.Event()
    stop.set()

    with pytest.raises(RecordingError):
        record(arm, rate_hz=100.0, clock=clock, sleep=clock.sleep,
               stop_event=stop)

    assert arm.zero_g_exit == 1


def test_record_rejects_unconnected_arm() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    arm.n = 0

    with pytest.raises(RecordingError):
        record(arm, rate_hz=100.0, clock=clock, sleep=clock.sleep)


class _StallAfterEnableArm(FakeArm):
    """Start dropping frames only after enable(), i.e. mid-recording."""

    def enable(self, attempts: int = 12) -> None:
        super().enable(attempts)
        self.stall_refreshes = 4


def test_record_skips_stale_cached_frames() -> None:
    clock = FakeClock()
    arm = _StallAfterEnableArm(clock, n=2, enabled=False)

    trajectory = record(
        arm, rate_hz=100.0, duration=0.09, clock=clock, sleep=clock.sleep)

    assert len(trajectory.samples) > 0
    times = [s.t for s in trajectory.samples]
    assert times == sorted(set(times))  # strictly increasing
    # Initial read plus 3 skipped stale refreshes produced no sample.
    assert arm.get_state_refresh_calls - len(trajectory.samples) >= 4


def test_record_attaches_partial_trajectory_on_error() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    arm.fail_after = 4

    with pytest.raises(RecordingError) as excinfo:
        record(arm, rate_hz=100.0, clock=clock, sleep=clock.sleep)

    partial = excinfo.value.trajectory
    assert partial is not None
    assert len(partial.samples) == 2
    assert "after 2 samples" in str(excinfo.value)
    assert arm.zero_g_exit == 1


def test_record_applies_mounting_gravity() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    record(arm, rate_hz=100.0, duration=0.03, gravity=(0.0, -9.81, 0.0),
           clock=clock, sleep=clock.sleep)

    assert arm.gravity_calls == [(0.0, -9.81, 0.0)]


def test_record_rejects_invalid_gravity_before_touching_arm() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    with pytest.raises(MountingError):
        record(arm, rate_hz=100.0, gravity=(0.0, 0.0, 0.0),
               clock=clock, sleep=clock.sleep)

    assert arm.get_state_calls == 0
    assert arm.gravity_calls == []


def test_record_zero_g_failure_still_disables_when_requested() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2, enabled=False)
    arm.zero_g_error = RuntimeError("zero-g rejected")

    with pytest.raises(RuntimeError, match="zero-g rejected"):
        record(arm, rate_hz=100.0, duration=0.03, zero_g=True,
               disable_after=True, clock=clock, sleep=clock.sleep)

    assert arm.enable_calls == 1
    assert arm.disable_calls == 1
    assert arm.enabled is False


def test_record_on_sample_receives_every_captured_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    captured = []

    trajectory = record(
        arm, rate_hz=100.0, duration=0.06, on_sample=captured.append,
        clock=clock, sleep=clock.sleep)

    assert captured == list(trajectory.samples)
    assert [s.t for s in captured] == pytest.approx(
        [0.0, 0.01, 0.02, 0.03, 0.04, 0.05])


def test_record_on_sample_can_attach_a_gripper_channel() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)
    captured = []

    trajectory = record(
        arm, rate_hz=100.0, duration=0.06, on_sample=captured.append,
        clock=clock, sleep=clock.sleep)
    channel = [
        GripperSample(sample.t, opening_mm=10.0 + 2.0 * i)
        for i, sample in enumerate(captured)
    ]

    attached = trajectory.with_gripper_samples(channel)

    assert attached.version == 3
    assert attached.gripper_samples == tuple(channel)
    assert attached.samples == trajectory.samples


def test_record_on_sample_failure_keeps_the_partial_trajectory() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    def fail_on_third_sample(sample) -> None:
        if sample.t >= 0.02:
            raise RuntimeError("gripper capture failed")

    with pytest.raises(RecordingError) as excinfo:
        record(arm, rate_hz=100.0, duration=0.2,
               on_sample=fail_on_third_sample,
               clock=clock, sleep=clock.sleep)

    partial = excinfo.value.trajectory
    assert partial is not None
    assert len(partial.samples) == 3
    assert "gripper capture failed" in str(excinfo.value)
    assert arm.zero_g_exit == 1


def test_record_rejects_a_non_callable_on_sample() -> None:
    clock = FakeClock()
    arm = FakeArm(clock, n=2)

    with pytest.raises(ValueError, match="on_sample"):
        record(arm, rate_hz=100.0, on_sample=42,
               clock=clock, sleep=clock.sleep)

    assert arm.get_state_calls == 0
