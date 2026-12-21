"""Trajectory playback through the firmware joint-follow servo loop.

Each control tick resamples the trajectory and calls
``Arm.joint_follow(q, dq, kp, kd)``. The firmware computes the gravity and
limit-wall feed-forward itself and slews the reference toward ``q`` with its own
joint-follow speed table. The command must be resent at least at 10 Hz (0.1 s
watchdog), so the default playback rate is 100 Hz.

Playback has three phases: an approach move to the first sample
(``movej_sync``), the joint-follow stream, and a final hold move (``movej``)
that takes over the servo loop. Approach and hold get a travel-based timeout
budget and tolerate a small steady-state residual, because the SDK's arrival
threshold is tighter than gravity droop on real arms.

The module imports no hardware SDK: the arm is duck-typed, and SDK errors are
recognized by class name so ``TransportError`` is re-raised unwrapped while
other failures become :class:`PlaybackError`.
"""

from __future__ import annotations

import bisect
import contextlib
import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Sequence

from .mounting import apply_gravity, validate_gravity
from .trajectory import Trajectory

log = logging.getLogger(__name__)

DEFAULT_KP = 30.0
DEFAULT_KD = 1.0

#: The firmware leaves the joint-follow session when it is not resent for
#: 0.1 s (fail-soft). Refuse rates that cannot keep it alive.
MIN_STREAM_RATE_HZ = 10.0

#: Slowest firmware joint speed limit (rad/s) used to size move budgets.
SPEED_LIMIT_RAD_S = 1.75
#: Approach/hold timeout budget: max(min_s, travel / (speed * limit) + margin).
APPROACH_TIMEOUT_MIN_S = 1.5
APPROACH_TIMEOUT_MARGIN_S = 1.5
HOLD_TIMEOUT_MIN_S = 2.0
HOLD_TIMEOUT_MARGIN_S = 1.5
#: Steady-state residual tolerated after an approach/hold timeout (rad).
APPROACH_TOLERANCE_RAD = 0.10
HOLD_TOLERANCE_RAD = 0.10


class PlaybackError(RuntimeError):
    """Raised when playback cannot start or fails during a phase.

    Attributes:
        stage: ``precondition`` | ``approach`` | ``stream`` | ``hold``.
        sample_index: 1-based sample where the failure happened.
        sample_total: Number of samples in the trajectory.
        elapsed_ms: Trajectory time at the failure (milliseconds).
        cause: Underlying exception, when there was one.
    """

    def __init__(self, message: str = "", *, stage: str = "",
                 sample_index: int = 1, sample_total: int = 0,
                 elapsed_ms: int = 0,
                 cause: BaseException | None = None):
        super().__init__(message)
        self.stage = str(stage)
        self.sample_index = int(sample_index)
        self.sample_total = int(sample_total)
        self.elapsed_ms = int(elapsed_ms)
        self.cause = cause


@dataclass(frozen=True)
class PlaybackProgress:
    """Progress of one :func:`play` call.

    Attributes:
        phase: ``approach`` | ``stream`` | ``hold``.
        sample_index: 1-based sample the playback has reached.
        sample_total: Number of samples in the trajectory.
        elapsed_ms: Trajectory time reached (milliseconds).
        duration_ms: Total trajectory duration (milliseconds).
    """

    phase: str
    sample_index: int
    sample_total: int
    elapsed_ms: int
    duration_ms: int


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


def _is_named_error(exc: BaseException, *names: str) -> bool:
    """Whether ``exc`` is (or subclasses) an SDK error with one of ``names``."""
    return any(cls.__name__ in names for cls in type(exc).__mro__)


def _unwrap_state(value: Any) -> Any:
    """Accept a state object, a dict, or an SDK ``Msg`` envelope."""
    if value is None:
        return None
    if isinstance(value, dict) or hasattr(value, "q"):
        return value
    inner = getattr(value, "value", None)
    return inner if inner is not None else value


def _state_field(state: Any, name: str, default: Any = None) -> Any:
    if state is None:
        return default
    if isinstance(state, dict):
        return state.get(name, default)
    return getattr(state, name, default)


def _state_q(state: Any, n: int) -> list[float] | None:
    q = _state_field(state, "q")
    if not isinstance(q, (list, tuple)) or len(q) != n:
        return None
    out: list[float] = []
    for v in q:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        f = float(v)
        if not math.isfinite(f):
            return None
        out.append(f)
    return out


def _state_flag(state: Any, name: str, default: bool = False) -> bool:
    val = _state_field(state, name, None)
    if val is None:
        return bool(default)
    return bool(val)


def _state_enabled_ok(state: Any) -> bool:
    """Missing fields count as enabled (real SDK frames always carry it)."""
    return _state_flag(state, "enabled", default=True)


def _state_faulted(state: Any) -> bool:
    return _state_flag(state, "faulted", default=False)


def _latest_state(get_state: Callable[[], Any] | None) -> Any:
    if get_state is None:
        return None
    try:
        return _unwrap_state(get_state())
    except Exception:  # noqa: BLE001 - an unreadable state counts as no state
        return None


def _fault_state(arm, get_state: Callable[[], Any] | None) -> Any:
    """State for the in-stream fault check: injected getter or cached frame."""
    if get_state is not None:
        return _latest_state(get_state)
    try:
        return _unwrap_state(arm.get_state())
    except Exception:  # noqa: BLE001 - treat as no state
        return None


def _stop_requested(stop_event) -> bool:
    return stop_event is not None and stop_event.is_set()


def _emit_progress(on_progress: Callable[[PlaybackProgress], None] | None,
                   progress: PlaybackProgress) -> None:
    if on_progress is None:
        return
    try:
        on_progress(progress)
    except Exception:  # noqa: BLE001 - a progress callback must not abort playback
        log.warning("trajectory playback progress callback raised", exc_info=True)


def _sdk_motion_lock(arm) -> Any:
    """The SDK's forward-motion lock (``Arm._motion_serial``), or a no-op."""
    lock = getattr(arm, "_motion_serial", None)
    if lock is not None and isinstance(lock, type(threading.RLock())):
        return lock
    return contextlib.nullcontext()


@contextlib.contextmanager
def _exact_move_timeout(arm, budget: float):
    """Set ``arm.move_timeout`` to ``budget`` for the call, then restore it."""
    had = hasattr(arm, "move_timeout")
    prev = getattr(arm, "move_timeout", None)
    try:
        setattr(arm, "move_timeout", float(budget))
    except Exception:  # noqa: BLE001 - some fakes refuse attribute writes
        log.debug("could not set arm.move_timeout (ignored)", exc_info=True)
        yield
        return
    try:
        yield
    finally:
        if had:
            try:
                setattr(arm, "move_timeout", prev)
            except Exception:  # noqa: BLE001
                pass
        else:
            try:
                delattr(arm, "move_timeout")
            except Exception:  # noqa: BLE001
                pass


def _move_call(arm, primary: str, fallback: str,
               q: Sequence[float], speed: float) -> None:
    mover = getattr(arm, primary, None) or getattr(arm, fallback, None)
    if mover is None:
        raise AttributeError(f"arm supports neither {primary} nor {fallback}")
    mover(list(q), speed)


def _move_with_budget(arm, primary: str, fallback: str,
                      q: Sequence[float], speed: float, budget: float) -> None:
    with _sdk_motion_lock(arm):
        with _exact_move_timeout(arm, budget):
            _move_call(arm, primary, fallback, q, speed)


def _tick_count(duration_s: float, speed: float, rate_hz: float) -> int:
    # Number of ticks including both endpoints; wall-clock jitter must never
    # drop a sample, so the sample phase is driven by the tick index.
    return int(math.ceil(duration_s / speed * rate_hz - 1e-9)) + 1


def _sample_index_at(times: Sequence[float], traj_t: float, total: int) -> int:
    """1-based index of the last sample at or before ``traj_t``, clamped."""
    idx = bisect.bisect_right(times, traj_t)
    if idx < 1:
        return 1
    if idx > total:
        return total
    return int(idx)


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
    get_state: Callable[[], Any] | None = None,
    on_progress: Callable[[PlaybackProgress], None] | None = None,
    approach_tolerance_rad: float = APPROACH_TOLERANCE_RAD,
    hold_tolerance_rad: float = HOLD_TOLERANCE_RAD,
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
        fault_check_every: Poll the state every N frames; 0 disables.
        gravity: Optional base-frame gravity vector for the mounting; written
            to the firmware (RAM only) before playback starts.
        get_state: Optional cached-state getter; when given, the hold targets
            the measured position and approach/hold timeout tolerance reads it
            instead of calling ``arm.get_state``.
        on_progress: Optional callback invoked with :class:`PlaybackProgress`
            for the approach, stream (start, every 10 frames, end) and hold.
        approach_tolerance_rad: Residual accepted after an approach timeout.
        hold_tolerance_rad: Residual accepted after a hold timeout.

    Returns:
        Playback statistics.

    Raises:
        PlaybackError: On a joint-count mismatch, a faulted arm, a fault
            during playback, or an approach/stream/hold failure (with
            ``stage`` and sample position populated).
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
    for value, label in ((approach_tolerance_rad, "approach_tolerance_rad"),
                         (hold_tolerance_rad, "hold_tolerance_rad")):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(float(value)) or float(value) < 0.0):
            raise ValueError(f"{label} must be a non-negative number")
    approach_tolerance_rad = float(approach_tolerance_rad)
    hold_tolerance_rad = float(hold_tolerance_rad)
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
    samples = trajectory.samples
    total = len(samples)
    t_first = samples[0].t
    t_last = samples[-1].t
    duration = trajectory.duration
    duration_ms = int(round(duration * 1000.0))
    times = [s.t for s in samples]
    n_ticks = _tick_count(duration, speed, rate_hz)
    check_every = int(fault_check_every)

    def emit(phase: str, index: int, elapsed_ms: int) -> None:
        _emit_progress(on_progress, PlaybackProgress(
            phase=phase,
            sample_index=max(1, min(total, int(index))),
            sample_total=total,
            elapsed_ms=max(0, min(duration_ms, int(elapsed_ms))),
            duration_ms=duration_ms,
        ))

    enabled_by_us = False
    frames = 0
    late_ticks = 0
    last_target: list[float] | None = None
    interrupted = False
    stream_start: float | None = None
    elapsed = 0.0

    try:
        if get_state is not None:
            initial = _latest_state(get_state)
        else:
            initial = _unwrap_state(arm.get_state(refresh=True, timeout=0.5))
        if initial is not None and _state_faulted(initial):
            raise PlaybackError(
                "arm is faulted: "
                + str(_state_field(initial, "fault_detail", "")),
                stage="precondition", sample_index=1, sample_total=total,
                elapsed_ms=0)
        if gravity is not None:
            apply_gravity(arm, gravity)
        if not bool(_state_field(initial, "enabled", False)):
            arm.enable()
            enabled_by_us = True

        if _stop_requested(stop_event):
            interrupted = True
        else:
            if approach:
                first_q = samples[0].q
                state = (_latest_state(get_state) if get_state is not None
                         else initial)
                current_q = _state_q(state, n_joints)
                if current_q is not None:
                    travel = max(abs(a - b)
                                 for a, b in zip(current_q, first_q))
                else:
                    # No state to size the travel: assume the arm may be half a
                    # turn away from the first sample.
                    travel = max(abs(float(v)) for v in first_q) + math.pi
                approach_budget = max(
                    APPROACH_TIMEOUT_MIN_S,
                    travel / (approach_speed * SPEED_LIMIT_RAD_S)
                    + APPROACH_TIMEOUT_MARGIN_S)
                emit("approach", 1, 0)
                try:
                    _move_with_budget(arm, "movej_sync", "movej",
                                      first_q, approach_speed,
                                      approach_budget)
                except Exception as exc:  # noqa: BLE001 - classified below
                    if _is_named_error(exc, "TransportError"):
                        raise
                    if _is_named_error(exc, "MotionTimeoutError"):
                        st = _latest_state(get_state)
                        q_now = _state_q(st, n_joints)
                        residual = (max(abs(a - b)
                                        for a, b in zip(q_now, first_q))
                                    if q_now is not None else float("inf"))
                        if (st is not None and _state_enabled_ok(st)
                                and not _state_faulted(st)
                                and residual <= approach_tolerance_rad):
                            log.info(
                                "approach timed out but residual %.3f rad "
                                "<= %.2f; continuing",
                                residual, approach_tolerance_rad)
                        else:
                            raise PlaybackError(
                                f"trajectory approach failed "
                                f"(sample 1/{total}): "
                                f"{type(exc).__name__}: {exc}",
                                stage="approach", sample_index=1,
                                sample_total=total, elapsed_ms=0,
                                cause=exc) from exc
                    else:
                        raise PlaybackError(
                            f"trajectory approach failed (sample 1/{total}): "
                            f"{type(exc).__name__}: {exc}",
                            stage="approach", sample_index=1,
                            sample_total=total, elapsed_ms=0,
                            cause=exc) from exc

            stream_start = clock()
            for _loop in range(loops):
                deadline = clock()
                try:
                    for tick in range(n_ticks):
                        if _stop_requested(stop_event):
                            interrupted = True
                            break
                        if tick == n_ticks - 1:
                            traj_t = t_last
                        else:
                            traj_t = t_first + min(
                                tick * period * speed, duration)
                        sample = trajectory.sample_at(traj_t)
                        current = _sample_index_at(times, traj_t, total)
                        elapsed_ms = int(round(
                            max(0.0, min(traj_t - t_first, duration))
                            * 1000.0))
                        elapsed_ms = max(0, min(duration_ms, elapsed_ms))
                        last_target = list(sample.q)
                        try:
                            arm.joint_follow(
                                list(sample.q),
                                [v * speed for v in sample.dq],
                                kp_vals,
                                kd_vals,
                            )
                        except Exception as exc:  # noqa: BLE001
                            if _is_named_error(exc, "TransportError"):
                                raise
                            raise PlaybackError(
                                f"trajectory replay failed at sample "
                                f"{current}/{total} "
                                f"(t={traj_t - t_first:.2f}s): "
                                f"{type(exc).__name__}: {exc}",
                                stage="stream", sample_index=current,
                                sample_total=total, elapsed_ms=elapsed_ms,
                                cause=exc) from exc
                        frames += 1
                        if (tick == 0 or frames % 10 == 0
                                or tick == n_ticks - 1):
                            emit("stream", current, elapsed_ms)
                        if check_every and frames % check_every == 0:
                            state = _fault_state(arm, get_state)
                            if state is not None and _state_faulted(state):
                                detail = str(
                                    _state_field(state, "fault_detail", "")
                                    or "")
                                raise PlaybackError(
                                    "arm faulted during playback at sample "
                                    f"{current}/{total}"
                                    + (f": {detail}" if detail else ""),
                                    stage="stream", sample_index=current,
                                    sample_total=total,
                                    elapsed_ms=elapsed_ms)
                        deadline += period
                        now = clock()
                        delay = deadline - now
                        if delay > 0.0:
                            sleep(delay)
                        else:
                            late_ticks += 1
                            deadline = now
                except KeyboardInterrupt:
                    interrupted = True
                    break
                if interrupted:
                    break

            if hold and last_target is not None:
                state_hold = _latest_state(get_state)
                q_hold = _state_q(state_hold, n_joints)
                hold_target = q_hold if q_hold is not None else list(last_target)
                emit("hold", total, duration_ms)
                try:
                    st_cur = _latest_state(get_state)
                    q_cur = _state_q(st_cur, n_joints)
                    if q_cur is not None and len(hold_target) == n_joints:
                        hold_travel = max(abs(a - b)
                                          for a, b in zip(q_cur, hold_target))
                    else:
                        hold_travel = 0.0
                    hold_budget = max(
                        HOLD_TIMEOUT_MIN_S,
                        hold_travel / (hold_speed * SPEED_LIMIT_RAD_S)
                        + HOLD_TIMEOUT_MARGIN_S)
                    _move_with_budget(arm, "movej", "movej_sync",
                                      hold_target, hold_speed, hold_budget)
                except Exception as exc:  # noqa: BLE001
                    if _is_named_error(exc, "TransportError"):
                        raise
                    if _is_named_error(exc, "MotionTimeoutError"):
                        st = _latest_state(get_state)
                        q_after = _state_q(st, n_joints)
                        residual = (max(abs(a - b)
                                        for a, b in zip(q_after, hold_target))
                                    if q_after is not None else float("inf"))
                        if (st is not None and _state_enabled_ok(st)
                                and not _state_faulted(st)
                                and residual <= hold_tolerance_rad):
                            log.info(
                                "hold timed out but residual %.3f rad "
                                "<= %.2f; treating as held",
                                residual, hold_tolerance_rad)
                        else:
                            raise PlaybackError(
                                f"trajectory hold failed "
                                f"(sample {total}/{total}): "
                                f"{type(exc).__name__}: {exc}",
                                stage="hold", sample_index=total,
                                sample_total=total, elapsed_ms=duration_ms,
                                cause=exc) from exc
                    else:
                        raise PlaybackError(
                            f"trajectory hold failed (sample {total}/{total}): "
                            f"{type(exc).__name__}: {exc}",
                            stage="hold", sample_index=total,
                            sample_total=total, elapsed_ms=duration_ms,
                            cause=exc) from exc
    finally:
        elapsed = clock() - stream_start if stream_start is not None else 0.0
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
