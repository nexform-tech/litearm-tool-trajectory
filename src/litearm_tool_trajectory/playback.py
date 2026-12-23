"""Trajectory playback through the firmware joint-follow servo loop.

Each control tick resamples the trajectory and calls
``Arm.joint_follow(q, dq, kp, kd)``. The firmware computes the gravity and
limit-wall feed-forward itself and slews the reference toward ``q`` with its own
joint-follow speed table. The command must be resent at least at 10 Hz (0.1 s
watchdog), so the default playback rate is 100 Hz.

Gripper events attached to samples pause the arm path: the interpolated pose is
streamed with zero velocity while an injected duck-typed gripper adapter runs
the recorded grasp/release action. After normal streaming a short settle window
keeps the last reference alive before the final hold move.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Sequence

from .mounting import apply_gravity, validate_gravity
from .trajectory import GripperEvent, Trajectory

log = logging.getLogger(__name__)

DEFAULT_KP = 30.0
DEFAULT_KD = 1.0
DEFAULT_SETTLE_S = 0.2
DEFAULT_GRIPPER_TIMEOUT_S = 60.0

#: The firmware leaves the joint-follow session when it is not resent for
#: 0.1 s (fail-soft). Refuse rates that cannot keep it alive.
MIN_STREAM_RATE_HZ = 10.0

#: A gripper adapter must provide these blocking methods. ``grasp``/``release``
#: return only after the command was acknowledged and a fresh telemetry/state
#: confirmation was observed; ``stop`` aborts an in-flight action. The playback
#: engine runs the action in a worker thread so it can keep streaming the arm
#: hold pose and enforce the timeout.
GRIPPER_METHODS = ("grasp", "release", "stop")


class PlaybackError(RuntimeError):
    """Raised when playback cannot start, the arm faults, or an event fails.

    Optional structured fields locate the failure for host diagnostics.
    ``stage`` is one of ``"precondition"``, ``"approach"``, ``"stream"``,
    ``"event"``, ``"settle"`` or ``"hold"``; event failures also carry the
    1-based ``event_index``, ``event_total``, ``action``, ``force_n``, the
    attached ``sample_index`` and ``sample_total``.
    """

    def __init__(
        self,
        message: str,
        *,
        stage: str | None = None,
        event_index: int | None = None,
        event_total: int | None = None,
        action: str | None = None,
        force_n: float | None = None,
        sample_index: int | None = None,
        sample_total: int | None = None,
        cause: BaseException | None = None,
    ):
        super().__init__(message)
        self.stage = stage
        self.event_index = event_index
        self.event_total = event_total
        self.action = action
        self.force_n = force_n
        self.sample_index = sample_index
        self.sample_total = sample_total
        self.cause = cause


class _StopPlayback(Exception):
    """Internal: ``stop_event`` was set."""


@dataclass(frozen=True)
class PlaybackStats:
    """Outcome of one :func:`play` call.

    ``frames`` counts trajectory frames and ``settle_frames`` the extra
    joint-follow frames sent in the end-of-playback settle window. Hold frames
    streamed while a gripper event runs are not counted in either field.
    """

    frames: int
    late_ticks: int
    elapsed_s: float
    interrupted: bool = False
    settle_frames: int = 0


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


def _raise_if_faulted(arm, *, stage: str, sample_total: int) -> None:
    state = _state_of(arm.get_state())
    if state is not None and getattr(state, "faulted", False):
        raise PlaybackError(
            "arm faulted during playback: "
            + str(getattr(state, "fault_detail", "")),
            stage=stage,
            sample_total=sample_total,
        )


def _event_error(
    event: GripperEvent,
    *,
    event_index: int,
    event_total: int,
    sample_total: int,
    message: str,
    cause: BaseException | None = None,
) -> PlaybackError:
    return PlaybackError(
        message,
        stage="event",
        event_index=event_index,
        event_total=event_total,
        action=event.action,
        force_n=event.force_n,
        sample_index=event.sample_index,
        sample_total=sample_total,
        cause=cause,
    )


def _check_gripper(gripper, event_count: int, sample_total: int) -> None:
    """Refuse an event-carrying trajectory before the arm moves."""
    if gripper is None:
        raise PlaybackError(
            "trajectory has gripper events but no gripper adapter was supplied",
            stage="precondition",
            event_total=event_count,
            sample_total=sample_total,
        )
    missing = [
        name for name in GRIPPER_METHODS
        if not callable(getattr(gripper, name, None))
    ]
    if missing:
        raise PlaybackError(
            "gripper adapter is missing " + ", ".join(f"{n}()" for n in missing),
            stage="precondition",
            event_total=event_count,
            sample_total=sample_total,
        )
    check = getattr(gripper, "check_ready", None)
    if not callable(check):
        return
    try:
        result = check()
    except Exception as exc:  # noqa: BLE001 - reported as a precondition
        raise PlaybackError(
            f"gripper is not ready: {exc}",
            stage="precondition",
            event_total=event_count,
            sample_total=sample_total,
            cause=exc,
        ) from exc
    if result is False:
        raise PlaybackError(
            "gripper is not ready",
            stage="precondition",
            event_total=event_count,
            sample_total=sample_total,
        )
    if isinstance(result, tuple):
        ready = bool(result[0]) if result else False
        if not ready:
            detail = result[1] if len(result) > 1 else None
            message = "gripper is not ready"
            if detail:
                message += f": {detail}"
            raise PlaybackError(
                message,
                stage="precondition",
                event_total=event_count,
                sample_total=sample_total,
            )


def _events_by_tick(
    trajectory: Trajectory,
    *,
    period: float,
    speed: float,
    n_ticks: int,
) -> dict[int, list[tuple[int, GripperEvent]]]:
    """Map each event to the first tick that reaches its sample time."""
    by_tick: dict[int, list[tuple[int, GripperEvent]]] = {}
    t_first = trajectory.samples[0].t
    for index, event in enumerate(trajectory.events, 1):
        event_t = trajectory.samples[event.sample_index].t
        offset = (event_t - t_first) / (period * speed)
        tick = int(math.ceil(offset - 1e-9))
        tick = max(0, min(tick, n_ticks - 1))
        by_tick.setdefault(tick, []).append((index, event))
    return by_tick


def _run_gripper_event(
    arm,
    gripper,
    event: GripperEvent,
    *,
    event_index: int,
    event_total: int,
    sample_total: int,
    q: Sequence[float],
    kp_vals: Sequence[float],
    kd_vals: Sequence[float],
    period: float,
    timeout_s: float,
    check_every: int,
    stop_event,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> None:
    """Hold ``q`` while the adapter executes one event."""
    zeros = [0.0] * len(q)
    outcome: dict[str, BaseException] = {}
    done = threading.Event()

    def worker() -> None:
        try:
            if event.action == "grasp":
                gripper.grasp(event.force_n)
            else:
                gripper.release()
        except BaseException as exc:  # noqa: BLE001 - reported to the engine
            outcome["error"] = exc
        finally:
            done.set()

    def stop_job() -> None:
        try:
            gripper.stop()
        except Exception as exc:  # noqa: BLE001 - best effort on abort
            log.warning("could not stop the gripper: %s", exc)
        thread.join(timeout=1.0)
        if thread.is_alive():
            log.warning("gripper action did not stop within 1 s")

    def check_fault() -> None:
        if not check_every:
            return
        state = _state_of(arm.get_state())
        if state is not None and getattr(state, "faulted", False):
            raise _event_error(
                event,
                event_index=event_index,
                event_total=event_total,
                sample_total=sample_total,
                message="arm faulted during playback: "
                        + str(getattr(state, "fault_detail", "")),
            )

    def timeout_error() -> PlaybackError:
        return _event_error(
            event,
            event_index=event_index,
            event_total=event_total,
            sample_total=sample_total,
            message=f"gripper {event.action} timed out after {timeout_s:g} s",
            cause=TimeoutError(f"{timeout_s:g} s"),
        )

    def hold_frame() -> None:
        try:
            arm.joint_follow(list(q), zeros, kp_vals, kd_vals)
        except Exception as exc:  # noqa: BLE001 - structured event failure
            raise _event_error(
                event,
                event_index=event_index,
                event_total=event_total,
                sample_total=sample_total,
                message=(f"arm hold failed during gripper "
                         f"{event.action}: {exc}"),
                cause=exc,
            ) from exc

    start = clock()
    deadline = start
    if _stop_requested(stop_event):
        raise _StopPlayback

    # Put the firmware reference on the interpolated pose before the action.
    hold_frame()
    held = 1
    if check_every and held % check_every == 0:
        check_fault()
    deadline += period

    thread = threading.Thread(
        target=worker,
        daemon=True,
        name=f"litearm-gripper-{event.action}",
    )
    thread.start()
    try:
        while not done.is_set():
            if _stop_requested(stop_event):
                raise _StopPlayback
            if clock() - start >= timeout_s:
                raise timeout_error()
            now = clock()
            delay = deadline - now
            if delay > 0.0:
                sleep(delay)
            else:
                deadline = now
            if done.is_set():
                break
            if _stop_requested(stop_event):
                raise _StopPlayback
            if clock() - start >= timeout_s:
                raise timeout_error()
            hold_frame()
            held += 1
            if check_every and held % check_every == 0:
                check_fault()
            deadline += period
        thread.join(timeout=1.0)
        error = outcome.get("error")
        if error is not None:
            raise _event_error(
                event,
                event_index=event_index,
                event_total=event_total,
                sample_total=sample_total,
                message=f"gripper {event.action} failed: {error}",
                cause=error,
            ) from error
        if check_every:
            check_fault()
    except BaseException:
        stop_job()
        raise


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
    settle_s: float = DEFAULT_SETTLE_S,
    gripper=None,
    gripper_timeout_s: float = DEFAULT_GRIPPER_TIMEOUT_S,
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
            No hold is sent after a fault or failed gripper event.
        hold_speed: ``speed`` argument (0..1) for the final hold move.
        settle_s: After a clean pass, keep streaming the last reference with
            zero velocity for this many seconds before the hold move, so the
            firmware reference and joint velocity converge before switching out
            of joint-follow. ``0`` disables the settle window.
        gripper: Optional duck-typed gripper adapter for trajectory events.
            It must provide blocking ``grasp(force_n)``, ``release()`` and
            ``stop()`` methods, and may provide ``check_ready()``.
        gripper_timeout_s: Per-event timeout while waiting for the adapter.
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
        PlaybackError: On a joint-count mismatch, a faulted arm, a fault
            reported during playback, or a failed/unready gripper adapter.
            Gripper failures carry structured event fields.
    """
    rate_hz = float(rate_hz)
    speed = float(speed)
    loops = int(loops)
    settle_s = float(settle_s)
    gripper_timeout_s = float(gripper_timeout_s)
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
    if not (math.isfinite(settle_s) and settle_s >= 0.0):
        raise ValueError("settle_s must be a non-negative number")
    if not (math.isfinite(gripper_timeout_s) and gripper_timeout_s > 0.0):
        raise ValueError("gripper_timeout_s must be a positive number")
    if gravity is not None:
        gravity = validate_gravity(gravity)

    n_joints = int(getattr(arm, "n", 0) or 0)
    if n_joints <= 0:
        raise PlaybackError(
            "arm reports no joints (not connected?)", stage="precondition")
    if n_joints != trajectory.n_joints:
        raise PlaybackError(
            f"trajectory has {trajectory.n_joints} joints, arm has {n_joints}",
            stage="precondition",
            sample_total=len(trajectory.samples),
        )
    kp_vals = _expand_gains(kp, n_joints, "kp")
    kd_vals = _expand_gains(kd, n_joints, "kd")

    if _stop_requested(stop_event):
        return PlaybackStats(0, 0, 0.0, interrupted=True)

    n_samples = len(trajectory.samples)
    events = tuple(trajectory.events)
    if events:
        _check_gripper(gripper, len(events), n_samples)

    period = 1.0 / rate_hz
    t_first = trajectory.samples[0].t
    t_last = trajectory.samples[-1].t
    duration = trajectory.duration
    # Number of ticks including both endpoints; wall-clock jitter must never
    # drop a sample, so the sample phase is driven by the tick index.
    n_ticks = int(math.ceil(duration / speed * rate_hz - 1e-9)) + 1
    settle_ticks = (
        int(math.ceil(settle_s * rate_hz - 1e-9)) if settle_s > 0.0 else 0)
    check_every = int(fault_check_every)
    events_by_tick = (
        _events_by_tick(
            trajectory, period=period, speed=speed, n_ticks=n_ticks)
        if events else {})

    enabled_by_us = False
    frames = 0
    settle_frames = 0
    late_ticks = 0
    sent_frames = 0
    last_target: tuple[float, ...] | None = None
    interrupted = False
    stream_start: float | None = None
    failed = False

    try:
        initial = _state_of(arm.get_state(refresh=True, timeout=0.5))
        if initial is not None and getattr(initial, "faulted", False):
            raise PlaybackError(
                "arm is faulted: " + str(getattr(initial, "fault_detail", "")),
                stage="precondition",
                sample_total=n_samples,
            )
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

            stream_completed = False
            try:
                for _ in range(loops):
                    deadline = clock()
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
                        tick_events = events_by_tick.get(tick)
                        if tick_events:
                            for event_index, event in tick_events:
                                _run_gripper_event(
                                    arm,
                                    gripper,
                                    event,
                                    event_index=event_index,
                                    event_total=len(events),
                                    sample_total=n_samples,
                                    q=sample.q,
                                    kp_vals=kp_vals,
                                    kd_vals=kd_vals,
                                    period=period,
                                    timeout_s=gripper_timeout_s,
                                    check_every=check_every,
                                    stop_event=stop_event,
                                    clock=clock,
                                    sleep=sleep,
                                )
                            # The event pause must not become tick debt.
                            deadline = clock()
                        arm.joint_follow(
                            list(sample.q),
                            [v * speed for v in sample.dq],
                            kp_vals,
                            kd_vals,
                        )
                        frames += 1
                        sent_frames += 1
                        if check_every and sent_frames % check_every == 0:
                            _raise_if_faulted(
                                arm, stage="stream", sample_total=n_samples)
                        deadline += period
                        now = clock()
                        delay = deadline - now
                        if delay > 0.0:
                            sleep(delay)
                        else:
                            late_ticks += 1
                            deadline = now
                stream_completed = True
            except (_StopPlayback, KeyboardInterrupt):
                interrupted = True

            if (stream_completed and hold and settle_ticks
                    and last_target is not None):
                zeros = [0.0] * n_joints
                deadline = clock()
                try:
                    for _ in range(settle_ticks):
                        if _stop_requested(stop_event):
                            raise _StopPlayback
                        arm.joint_follow(
                            list(last_target), zeros, kp_vals, kd_vals)
                        settle_frames += 1
                        if check_every and settle_frames % check_every == 0:
                            _raise_if_faulted(
                                arm, stage="settle", sample_total=n_samples)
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
    except BaseException:
        failed = True
        raise
    finally:
        elapsed = clock() - stream_start if stream_start is not None else 0.0
        if hold and last_target is not None and not failed:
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
        settle_frames=settle_frames,
    )
