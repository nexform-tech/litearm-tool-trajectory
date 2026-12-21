"""Interactive trajectory recording.

The recorder polls ``Arm.get_state(refresh=True)`` at a fixed rate. With
``zero_g=True`` it first enters the firmware zero-gravity hand-guiding mode
(``Arm.zero_g()``), so an operator can drag the arm while its joint states are
sampled. The passive state stream runs at 100 Hz, so 100 Hz is the natural
sampling rate.
"""

from __future__ import annotations

import logging
import math
import time
from contextlib import nullcontext
from datetime import datetime, timezone
from typing import Callable, Sequence

from .mounting import apply_gravity, validate_gravity
from .trajectory import Sample, Trajectory

log = logging.getLogger(__name__)


class RecordingError(RuntimeError):
    """Raised when recording cannot start or fails.

    When the failure happens after some samples were captured, ``trajectory``
    holds the partial recording so the caller can still persist it.
    """

    def __init__(self, message: str, *, trajectory: Trajectory | None = None):
        super().__init__(message)
        self.trajectory = trajectory


def _read_state(arm, frame_timeout: float):
    msg = arm.get_state(refresh=True, timeout=frame_timeout)
    state = getattr(msg, "value", msg)
    if state is None:
        raise RecordingError("no state frame received from the arm")
    return msg, state


def _build_trajectory(
    samples: list[Sample],
    n_joints: int,
    zero_g: bool,
    rate_hz: float,
    arm,
) -> Trajectory:
    return Trajectory(
        samples=samples,
        n_joints=n_joints,
        source="zero_g" if zero_g else "stream",
        rate_hz=rate_hz,
        created=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        firmware=getattr(arm, "firmware", None),
    )


def _emit_sample(on_sample: Callable[[Sample], None] | None,
                 sample: Sample) -> None:
    if on_sample is None:
        return
    try:
        on_sample(sample)
    except Exception:  # noqa: BLE001 - a sample callback must not abort recording
        log.warning("recording sample callback raised", exc_info=True)


def record(
    arm,
    rate_hz: float = 100.0,
    *,
    zero_g: bool = True,
    duration: float | None = None,
    frame_timeout: float = 0.5,
    stop_event=None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    disable_after: bool = False,
    gravity: Sequence[float] | None = None,
    on_sample: Callable[[Sample], None] | None = None,
    max_samples: int | None = None,
) -> Trajectory:
    """Record joint states until ``duration`` elapses or Ctrl+C is pressed.

    Args:
        arm: Connected ``litearm.Arm`` (or a compatible object).
        rate_hz: Sampling rate. The SDK's passive state stream is 100 Hz.
        zero_g: Enter zero-gravity hand-guiding while recording.
        duration: Stop after this many seconds; ``None`` means until Ctrl+C.
        frame_timeout: Timeout for each new state frame, in seconds.
        stop_event: Optional ``threading.Event``; setting it stops recording.
        clock: Monotonic clock, injectable for tests.
        sleep: Sleep function, injectable for tests.
        disable_after: Disable the arm afterwards if this call enabled it.
        gravity: Optional base-frame gravity vector for the mounting; written
            to the firmware (RAM only) before recording starts.
        on_sample: Optional callback invoked with each captured sample.
        max_samples: Optional cap on captured samples; recording stops cleanly
            once it is reached and returns what was captured.

    Returns:
        The recorded trajectory (``source="zero_g"`` or ``"stream"``).

    Raises:
        RecordingError: If the arm is unusable, no sample was captured, or the
            session failed after samples were captured (the partial recording
            is attached as ``RecordingError.trajectory``).
    """
    rate_hz = float(rate_hz)
    if not (math.isfinite(rate_hz) and rate_hz > 0.0):
        raise ValueError("rate_hz must be a positive number")
    if duration is not None:
        duration = float(duration)
        if not (math.isfinite(duration) and duration > 0.0):
            raise ValueError("duration must be a positive number")
    if not (math.isfinite(frame_timeout) and frame_timeout > 0.0):
        raise ValueError("frame_timeout must be a positive number")
    if max_samples is not None:
        if (isinstance(max_samples, bool) or not isinstance(max_samples, int)
                or max_samples < 1):
            raise ValueError("max_samples must be a positive integer")
    if gravity is not None:
        gravity = validate_gravity(gravity)

    n_joints = int(getattr(arm, "n", 0) or 0)
    if n_joints <= 0:
        raise RecordingError("arm reports no joints (not connected?)")

    _, initial_state = _read_state(arm, frame_timeout)
    enabled_by_us = False
    period = 1.0 / rate_hz
    start_wall = clock()
    deadline = clock()
    first_stamp: float | None = None
    last_stamp: float | None = None
    samples: list[Sample] = []
    failure: Exception | None = None

    def pace(current: float) -> float:
        current += period
        now = clock()
        delay = current - now
        if delay > 0.0:
            sleep(delay)
        elif -delay > period:
            current = now  # fell far behind: drop the debt
        return current

    try:
        if gravity is not None:
            apply_gravity(arm, gravity)
        if zero_g and not bool(getattr(initial_state, "enabled", False)):
            arm.enable()
            enabled_by_us = True
        session = arm.zero_g() if zero_g else nullcontext()
        try:
            with session:
                try:
                    while True:
                        if (duration is not None
                                and clock() - start_wall >= duration):
                            break
                        if stop_event is not None and stop_event.is_set():
                            break
                        msg, state = _read_state(arm, frame_timeout)
                        q = tuple(float(v) for v in getattr(state, "q", ()))
                        raw_dq = getattr(state, "dq", None)
                        dq = (tuple(float(v) for v in raw_dq)
                              if raw_dq is not None
                              else tuple(0.0 for _ in q))
                        if len(q) != n_joints or len(dq) != n_joints:
                            raise RecordingError(
                                f"state has {len(q)} joints, "
                                f"expected {n_joints}")
                        stamp = getattr(msg, "timestamp", 0.0) or clock()
                        if first_stamp is None:
                            first_stamp = stamp
                        if last_stamp is not None and stamp <= last_stamp:
                            # get_state(refresh=True) returns the cached frame
                            # with its old timestamp when the stream stalls;
                            # skip it instead of duplicating a sample time.
                            deadline = pace(deadline)
                            continue
                        last_stamp = stamp
                        sample = Sample(
                            t=max(0.0, stamp - first_stamp), q=q, dq=dq)
                        samples.append(sample)
                        _emit_sample(on_sample, sample)
                        if (max_samples is not None
                                and len(samples) >= max_samples):
                            break
                        deadline = pace(deadline)
                except KeyboardInterrupt:
                    pass
        except Exception as exc:  # noqa: BLE001 - re-raised below
            failure = exc
    finally:
        if disable_after and enabled_by_us:
            try:
                arm.disable()
            except Exception as exc:  # noqa: BLE001 - best effort on teardown
                log.warning("could not disable the arm: %s", exc)

    if failure is not None:
        partial = None
        if samples:
            try:
                partial = _build_trajectory(
                    samples, n_joints, zero_g, rate_hz, arm)
            except Exception as exc:  # noqa: BLE001 - keep the original error
                log.warning("could not build the partial trajectory: %s", exc)
            raise RecordingError(
                f"recording failed after {len(samples)} samples: {failure}",
                trajectory=partial) from failure
        raise failure

    if not samples:
        raise RecordingError("recording stopped before any sample was captured")

    return _build_trajectory(samples, n_joints, zero_g, rate_hz, arm)
