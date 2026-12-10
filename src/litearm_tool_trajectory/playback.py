"""Trajectory playback through the firmware joint-follow servo loop.

Each control tick resamples the trajectory and calls
``Arm.joint_follow(q, dq, kp, kd)``. The firmware computes the gravity and
limit-wall feed-forward itself and slews the reference toward ``q`` with its own
joint-follow speed table. The command must be resent at least at 10 Hz (0.1 s
watchdog), so the default playback rate is 100 Hz.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import Callable, Sequence

from .mounting import apply_gravity, validate_gravity
from .trajectory import Trajectory

log = logging.getLogger(__name__)

DEFAULT_KP = 30.0
DEFAULT_KD = 1.0

#: The firmware leaves the joint-follow session when it is not resent for
#: 0.1 s (fail-soft). Refuse rates that cannot keep it alive.
MIN_STREAM_RATE_HZ = 10.0


class PlaybackError(RuntimeError):
    """Raised when playback cannot start or the arm reports a fault."""


class _StopPlayback(Exception):
    """Internal: ``stop_event`` was set."""


@dataclass(frozen=True)
class PlaybackStats:
    """Outcome of one :func:`play` call."""

    frames: int
    late_ticks: int
    elapsed_s: float
    interrupted: bool = False


def _expand_gains(value: float | Sequence[float], n: int, name: str) -> list[float]:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be numbers, not booleans")
    if isinstance(value, (int, float)):
        vals = [float(value)] * n
    elif isinstance(value, str):
        raise ValueError(f"{name} must be a number or a sequence of numbers")
    else:
        vals = [float(v) for v in value]
    if len(vals) == 1:
        vals = vals * n  # one value broadcasts to every joint
    if len(vals) != n:
        raise ValueError(
            f"{name} needs {n} values or one value (got {len(vals)})")
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"{name} contains non-finite values")
    return vals


def _state_of(msg):
    return getattr(msg, "value", msg)


def _move_to(arm, q: Sequence[float], speed: float) -> None:
    mover = getattr(arm, "movej_sync", None) or getattr(arm, "movej", None)
    if mover is None:
        raise PlaybackError("arm has neither movej_sync nor movej")
    mover(list(q), speed=speed)


def _stop_requested(stop_event) -> bool:
    return stop_event is not None and stop_event.is_set()


def play(
    arm,
    trajectory: Trajectory,
    *,
    rate_hz: float = 100.0,
    speed: float = 1.0,
    kp: float | Sequence[float] = DEFAULT_KP,
    kd: float | Sequence[float] = DEFAULT_KD,
    approach: bool = True,
    approach_speed: float = 0.5,
    loops: int = 1,
    hold: bool = True,
    hold_speed: float = 0.3,
    stop_event=None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    disable_after: bool = False,
    fault_check_every: int = 10,
    gravity: Sequence[float] | None = None,
) -> PlaybackStats:
    """Stream ``trajectory`` to the arm with ``joint_follow`` at ``rate_hz``.

    Args:
        arm: Connected ``litearm.Arm`` (or a compatible object).
        trajectory: Validated trajectory to play.
        rate_hz: Streaming rate; must be at least 10 Hz (the firmware drops out
            of the servo loop after 0.1 s without a command).
        speed: Playback speed factor (``2.0`` = twice as fast).
        kp: Position gain, scalar or one value per joint.
        kd: Damping gain, scalar or one value per joint.
        approach: Move to the first sample with ``movej_sync`` before streaming.
        approach_speed: ``speed`` argument (0..1) for the approach move.
        loops: Number of times to play the trajectory.
        hold: Command a final ``movej`` to the last target so the arm holds.
        hold_speed: ``speed`` argument (0..1) for the final hold move.
        stop_event: Optional ``threading.Event``; setting it stops playback.
        clock: Monotonic clock, injectable for tests.
        sleep: Sleep function, injectable for tests.
        disable_after: Disable the arm afterwards if this call enabled it.
        fault_check_every: Poll the cached state every N frames; 0 disables.
        gravity: Optional base-frame gravity vector for the mounting; written
            to the firmware (RAM only) before playback starts.

    Returns:
        Playback statistics.

    Raises:
        PlaybackError: On a joint-count mismatch, a faulted arm, or a fault
            reported during playback.
    """
    rate_hz = float(rate_hz)
    speed = float(speed)
    loops = int(loops)
    if not (math.isfinite(rate_hz) and rate_hz >= MIN_STREAM_RATE_HZ):
        raise ValueError(
            f"rate_hz must be at least {MIN_STREAM_RATE_HZ:g} Hz "
            f"(joint_follow 0.1 s watchdog)")
    if not (math.isfinite(speed) and speed > 0.0):
        raise ValueError("speed must be a positive number")
    if loops < 1:
        raise ValueError("loops must be >= 1")
    if not 0.0 <= approach_speed <= 1.0:
        raise ValueError("approach_speed must be within 0..1")
    if not 0.0 <= hold_speed <= 1.0:
        raise ValueError("hold_speed must be within 0..1")
    if gravity is not None:
        gravity = validate_gravity(gravity)

    n_joints = int(getattr(arm, "n", 0) or 0)
    if n_joints <= 0:
        raise PlaybackError("arm reports no joints (not connected?)")
    if n_joints != trajectory.n_joints:
        raise PlaybackError(
            f"trajectory has {trajectory.n_joints} joints, arm has {n_joints}")
    kp_vals = _expand_gains(kp, n_joints, "kp")
    kd_vals = _expand_gains(kd, n_joints, "kd")

    if _stop_requested(stop_event):
        return PlaybackStats(0, 0, 0.0, interrupted=True)

    period = 1.0 / rate_hz
    t_first = trajectory.samples[0].t
    t_last = trajectory.samples[-1].t
    duration = trajectory.duration
    # Number of ticks including both endpoints; wall-clock jitter must never
    # drop a sample, so the sample phase is driven by the tick index.
    n_ticks = int(math.ceil(duration / speed * rate_hz - 1e-9)) + 1
    check_every = int(fault_check_every)

    enabled_by_us = False
    frames = 0
    late_ticks = 0
    last_target: tuple[float, ...] | None = None
    interrupted = False
    stream_start: float | None = None

    try:
        initial = _state_of(arm.get_state(refresh=True, timeout=0.5))
        if initial is not None and getattr(initial, "faulted", False):
            raise PlaybackError(
                "arm is faulted: " + str(getattr(initial, "fault_detail", "")))
        if gravity is not None:
            apply_gravity(arm, gravity)
        if not bool(getattr(initial, "enabled", False)):
            arm.enable()
            enabled_by_us = True

        if _stop_requested(stop_event):
            interrupted = True
        else:
            if approach:
                _move_to(arm, trajectory.samples[0].q, approach_speed)
            stream_start = clock()
            for _ in range(loops):
                t0 = clock()
                deadline = t0
                try:
                    for tick in range(n_ticks):
                        if _stop_requested(stop_event):
                            raise _StopPlayback
                        if tick == n_ticks - 1:
                            traj_t = t_last
                        else:
                            traj_t = t_first + min(
                                tick * period * speed, duration)
                        sample = trajectory.sample_at(traj_t)
                        last_target = sample.q
                        arm.joint_follow(
                            list(sample.q),
                            [v * speed for v in sample.dq],
                            kp_vals,
                            kd_vals,
                        )
                        frames += 1
                        if check_every and frames % check_every == 0:
                            state = _state_of(arm.get_state())
                            if (state is not None
                                    and getattr(state, "faulted", False)):
                                raise PlaybackError(
                                    "arm faulted during playback: "
                                    + str(getattr(state, "fault_detail", "")))
                        deadline += period
                        now = clock()
                        delay = deadline - now
                        if delay > 0.0:
                            sleep(delay)
                        else:
                            late_ticks += 1
                            deadline = now
                except (_StopPlayback, KeyboardInterrupt):
                    interrupted = True
                    break
    finally:
        elapsed = clock() - stream_start if stream_start is not None else 0.0
        if hold and last_target is not None:
            try:
                _move_to(arm, last_target, hold_speed)
            except Exception as exc:  # noqa: BLE001 - best effort on teardown
                log.warning("could not command a final hold move: %s", exc)
        if disable_after and enabled_by_us:
            try:
                arm.disable()
            except Exception as exc:  # noqa: BLE001 - best effort on teardown
                log.warning("could not disable the arm: %s", exc)

    return PlaybackStats(
        frames=frames,
        late_ticks=late_ticks,
        elapsed_s=elapsed,
        interrupted=interrupted,
    )
