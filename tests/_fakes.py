"""Hardware-free test doubles for the litearm Arm API surface we use."""

from __future__ import annotations

import threading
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
        #: Mirrors the SDK's motion lock and move timeout.
        self._motion_serial = threading.RLock()
        self.move_timeout = 15.0

        self.enable_calls = 0
        self.disable_calls = 0
        self.zero_g_enter = 0
        self.zero_g_exit = 0
        self.get_state_calls = 0
        self.get_state_refresh_calls = 0
        self.joint_follow_calls: list[tuple[list, list, list, list]] = []
        self.movej_sync_calls: list[tuple[list, float]] = []
        self.movej_calls: list[tuple[list, float]] = []
        self.sync_timeout_seen: list[float] = []
        self.hold_timeout_seen: list[float] = []
        self.sync_hook = None
        self.hold_hook = None
        self.follow_hook = None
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
        if self.follow_hook is not None:
            self.follow_hook(self, len(self.joint_follow_calls), q, dq)
        if self.joint_follow_error is not None:
            raise self.joint_follow_error

    def movej_sync(self, q, speed: float = 1.0) -> None:
        self.sync_timeout_seen.append(self.move_timeout)
        if self.sync_hook is not None:
            self.sync_hook(self, q, speed)
        if self.movej_error is not None:
            raise self.movej_error
        self.movej_sync_calls.append((list(q), float(speed)))

    def movej(self, q, speed: float = 1.0) -> None:
        self.hold_timeout_seen.append(self.move_timeout)
        if self.hold_hook is not None:
            self.hold_hook(self, q, speed)
        self.movej_calls.append((list(q), float(speed)))

    def set_gravity_vector(self, g) -> None:
        if self.gravity_error is not None:
            raise self.gravity_error
        self.gravity_calls.append(tuple(float(v) for v in g))

    def close(self) -> None:
        self.close_calls += 1
