"""Hardware-free test doubles for the litearm Arm API surface we use."""

from __future__ import annotations

import threading
import time
from contextlib import contextmanager


class FakeClock:
    """Deterministic monotonic clock; ``sleep`` advances it."""

    def __init__(self, start: float = 0.0):
        self.now = float(start)

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        if seconds > 0.0:
            self.now += seconds
        # Yield so worker threads (e.g. gripper actions) can make progress.
        time.sleep(0)

    def advance(self, seconds: float) -> None:
        self.now += max(0.0, seconds)


class FakeMsg:
    """Stand-in for ``litearm.Msg``: value + timestamp envelope."""

    def __init__(self, value, timestamp: float, hz: float = 100.0):
        self.value = value
        self.timestamp = timestamp
        self.hz = hz


class FakeState:
    """Stand-in for ``litearm.RobotState`` with the attributes we read."""

    def __init__(self, q, dq, *, enabled: bool, faulted: bool = False):
        self.q = list(q)
        self.dq = list(dq)
        self.enabled = enabled
        self.faulted = faulted
        self.fault_detail = "FAULT" if faulted else ""
        self.mode_name = "MOVE_J"


class FakeArm:
    """Minimal Arm double: state stream, zero-g session, motion entry points."""

    def __init__(
        self,
        clock: FakeClock,
        n: int = 7,
        *,
        frame_period: float = 0.01,
        enabled: bool = False,
        q_start: float = 0.0,
        q_step: float = 0.01,
        firmware: str = "LitearmFake1.0",
    ):
        self.clock = clock
        self.n = n
        self.frame_period = frame_period
        self.enabled = enabled
        self.faulted = False
        self.q_start = q_start
        self.q_step = q_step
        self.firmware = firmware

        self.enable_calls = 0
        self.disable_calls = 0
        self.zero_g_enter = 0
        self.zero_g_exit = 0
        self.get_state_calls = 0
        self.get_state_refresh_calls = 0
        self.joint_follow_calls: list[tuple[list, list, list, list]] = []
        self.movej_sync_calls: list[tuple[list, float]] = []
        self.movej_calls: list[tuple[list, float]] = []
        self.call_log: list[tuple] = []
        self.close_calls = 0
        self.interrupt_at: int | None = None
        self.fail_after: int | None = None
        self.stall_refreshes = 0
        self.zero_g_error: Exception | None = None
        self.movej_error: Exception | None = None
        self.joint_follow_error: Exception | None = None
        self.gravity_error: Exception | None = None
        self.gravity_calls: list[tuple[float, float, float]] = []
        self._last_stamp = 0.0
        self._last = FakeState(
            [q_start] * n, [0.0] * n, enabled=enabled, faulted=self.faulted)

    def enable(self, attempts: int = 12) -> None:
        self.enable_calls += 1
        self.enabled = True

    def fault(self, detail: str = "FAULT") -> None:
        """Make both fresh and cached state reports faulted."""
        self.faulted = True
        self._last.faulted = True
        self._last.fault_detail = detail

    def disable(self) -> None:
        self.disable_calls += 1
        self.enabled = False

    def get_state(self, refresh: bool = False, timeout: float = 0.5):
        self.get_state_calls += 1
        if refresh:
            self.get_state_refresh_calls += 1
            if self.interrupt_at is not None and self.get_state_calls >= self.interrupt_at:
                raise KeyboardInterrupt
            if self.fail_after is not None and self.get_state_calls >= self.fail_after:
                raise RuntimeError("fake state stream failure")
            if self.stall_refreshes > 0:
                # Model a stalled stream: get_state(refresh=True) returns the
                # cached frame with its old timestamp.
                self.stall_refreshes -= 1
                return FakeMsg(self._last, timestamp=self._last_stamp)
            self.clock.advance(self.frame_period)
            q = self.q_start + self.q_step * self.get_state_refresh_calls
            self._last = FakeState(
                [q] * self.n,
                [self.q_step] * self.n,
                enabled=self.enabled,
                faulted=self.faulted,
            )
            self._last_stamp = self.clock.now
        return FakeMsg(self._last, timestamp=self._last_stamp)

    @contextmanager
    def zero_g(self, period: float = 0.04):
        self.zero_g_enter += 1
        if self.zero_g_error is not None:
            raise self.zero_g_error
        try:
            yield self
        finally:
            self.zero_g_exit += 1

    def joint_follow(self, q, dq, kp, kd) -> None:
        self.joint_follow_calls.append(
            (list(q), list(dq), list(kp), list(kd)))
        self.call_log.append(("joint_follow", list(q), list(dq)))
        if self.joint_follow_error is not None:
            raise self.joint_follow_error

    def movej_sync(self, q, speed: float = 1.0) -> None:
        if self.movej_error is not None:
            raise self.movej_error
        self.movej_sync_calls.append((list(q), float(speed)))
        self.call_log.append(("movej_sync", list(q), float(speed)))

    def movej(self, q, speed: float = 1.0) -> None:
        self.movej_calls.append((list(q), float(speed)))
        self.call_log.append(("movej", list(q), float(speed)))

    def set_gravity_vector(self, g) -> None:
        if self.gravity_error is not None:
            raise self.gravity_error
        self.gravity_calls.append(tuple(float(v) for v in g))

    def close(self) -> None:
        self.close_calls += 1


class FakeGripper:
    """Duck-typed gripper adapter double for event playback tests.

    ``calls`` records ``(action, force_n, follow_count)`` where ``follow_count``
    is the arm's joint-follow call count when the action started. Set
    ``blocking`` to keep the action in flight until ``stop()`` is called, which
    models a slow gripper and exercises timeout/stop handling.
    """

    def __init__(self, arm=None):
        self.arm = arm
        self.calls: list[tuple[str, float | None, int | None]] = []
        self.follow_calls: list[tuple[float, float]] = []
        self.stop_calls = 0
        self.check_ready_calls = 0
        self.ready = True
        self.ready_error: Exception | None = None
        self.grasp_error: Exception | None = None
        self.release_error: Exception | None = None
        self.follow_error: Exception | None = None
        self.blocking = False
        self.on_call = None
        self.on_follow = None
        self.stopped = threading.Event()

    def check_ready(self):
        self.check_ready_calls += 1
        if self.ready_error is not None:
            raise self.ready_error
        return self.ready

    def _record(self, action: str, force_n: float | None) -> None:
        follows = (
            len(self.arm.joint_follow_calls) if self.arm is not None else None)
        self.calls.append((action, force_n, follows))
        if self.on_call is not None:
            self.on_call()

    def _wait_if_blocking(self) -> None:
        if self.blocking:
            self.stopped.wait(timeout=10.0)

    def grasp(self, force_n) -> None:
        self._record("grasp", force_n)
        self._wait_if_blocking()
        if self.grasp_error is not None:
            raise self.grasp_error

    def release(self) -> None:
        self._record("release", None)
        self._wait_if_blocking()
        if self.release_error is not None:
            raise self.release_error

    def follow(self, opening_mm, rate_mm_s: float = 0.0) -> None:
        call = (float(opening_mm), float(rate_mm_s))
        self.follow_calls.append(call)
        if self.arm is not None:
            self.arm.call_log.append(("follow",) + call)
        if self.on_follow is not None:
            self.on_follow()
        if self.follow_error is not None:
            raise self.follow_error

    def stop(self) -> None:
        self.stop_calls += 1
        self.stopped.set()
