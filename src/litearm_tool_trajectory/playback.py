"""Trajectory playback through the firmware joint-follow servo loop.

Each control tick resamples the trajectory and calls
``Arm.joint_follow(q, dq, kp, kd)``. The firmware computes the gravity and
limit-wall feed-forward itself and slews the reference toward ``q`` with its own
joint-follow speed table. The command must be resent at least at 10 Hz (0.1 s
watchdog), so the default playback rate is 100 Hz.

Gripper events attached to samples pause the arm path: the interpolated pose is
streamed with zero velocity while an injected duck-typed gripper adapter runs
the recorded grasp/release action. A continuous gripper channel is streamed on
the same trajectory clock (``follow()``) through every playback phase.

After normal streaming the engine keeps streaming zero-velocity joint-follow
frames for a configurable duration (``hold_mode="follow"``, the default) so the
hand-off to a firmware move cannot excite the endpoint ringing reported in
issue #7. ``hold_mode="move"`` opts into the legacy short settle plus final
``movej`` hold.

Accelerated playback (``speed > 1``) is preflighted against the firmware
joint-follow speed limit (``jp->jf_vel_max``): every joint's peak trajectory
velocity times ``speed`` must stay within its limit, otherwise the request is
rejected with a structured precondition error (or clamped to the largest
trackable speed with ``clamp_speed=True``) instead of streaming a reference
faster than the firmware slew can follow, which cuts corners through points
that were never taught.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from bisect import bisect_right
from dataclasses import dataclass
from typing import Callable, Sequence

from .mounting import apply_gravity, validate_gravity
from .trajectory import GripperEvent, Trajectory

log = logging.getLogger(__name__)

DEFAULT_KP = 30.0
DEFAULT_KD = 1.0
DEFAULT_SETTLE_S = 0.2
DEFAULT_GRIPPER_TIMEOUT_S = 60.0
DEFAULT_HOLD_MODE = "follow"
HOLD_MODES = ("move", "follow")
DEFAULT_HOLD_S = 1.0

#: Default per-joint joint-follow speed limit in rad/s (firmware
#: ``jf_vel_max``, 0x26 item31, defaults of the 7-joint LiteArm, firmware
#: 1.14.3+). The accelerated-playback preflight compares
#: ``peak |dq_i| * speed`` against this table when no ``max_joint_speed`` is
#: given and the trajectory has 7 joints.
DEFAULT_MAX_JOINT_SPEED = (6.283, 6.283, 5.864, 5.864, 20.944, 20.944, 20.944)

#: The firmware leaves the joint-follow session when it is not resent for
#: 0.1 s (fail-soft). Refuse rates that cannot keep it alive.
MIN_STREAM_RATE_HZ = 10.0

#: A gripper adapter must provide these blocking methods. ``grasp``/``release``
#: return only after the command was acknowledged and a fresh telemetry/state
#: confirmation was observed; ``stop`` aborts an in-flight action. The playback
#: engine runs the action in a worker thread so it can keep streaming the arm
#: hold pose and enforce the timeout.
GRIPPER_METHODS = ("grasp", "release", "stop")

#: A continuous gripper channel needs these methods: ``follow(opening_mm,
#: rate_mm_s=...)`` commands the interpolated opening (non-blocking) and
#: ``stop`` aborts the stream on stop/fault. ``check_ready`` is optional.
CONTINUOUS_GRIPPER_METHODS = ("follow", "stop")


class PlaybackError(RuntimeError):
    """Raised when playback cannot start, the arm faults, or the gripper fails.

    Optional structured fields locate the failure for host diagnostics.
    ``stage`` is one of ``"precondition"``, ``"approach"``, ``"stream"``,
    ``"event"``, ``"settle"`` or ``"hold"``; event failures also carry the
    1-based ``event_index``, ``event_total``, ``action``, ``force_n``, the
    attached ``sample_index`` and ``sample_total``. Continuous ``follow()``
    failures carry the phase in ``stage`` and the adapter exception in
    ``cause``. An accelerated-playback preflight rejection carries the binding
    0-based ``joint_index``, its peak recorded speed ``joint_speed`` (rad/s),
    the allowed ``speed_limit`` (rad/s), the ``requested_speed`` and the
    largest trackable speed factor ``max_speed``.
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
        joint_index: int | None = None,
        joint_speed: float | None = None,
        speed_limit: float | None = None,
        requested_speed: float | None = None,
        max_speed: float | None = None,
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
        self.joint_index = joint_index
        self.joint_speed = joint_speed
        self.speed_limit = speed_limit
        self.requested_speed = requested_speed
        self.max_speed = max_speed


class _StopPlayback(Exception):
    """Internal: ``stop_event`` was set."""


@dataclass(frozen=True)
class PlaybackStats:
    """Outcome of one :func:`play` call.

    ``frames`` counts trajectory frames, ``settle_frames`` the extra
    joint-follow frames sent in the end-of-playback settle window, and
    ``hold_frames`` the zero-velocity frames of a ``hold_mode="follow"``
    hold. Hold frames streamed while a gripper event runs are not counted in
    any of those fields. ``gripper_frames`` counts continuous ``follow()``
    commands sent to the gripper adapter (approach, stream, event pauses,
    settle and hold). ``effective_speed`` is the speed factor actually used:
    the requested ``speed`` unless the accelerated-playback preflight clamped
    it to the largest trackable speed.
    """

    frames: int
    late_ticks: int
    elapsed_s: float
    interrupted: bool = False
    settle_frames: int = 0
    hold_frames: int = 0
    gripper_frames: int = 0
    effective_speed: float = 1.0


def _expand_gains(value: float | Sequence[float], n: int, name: str) -> list[float]:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be numbers, not booleans")
    if isinstance(value, (int, float)):
        vals = [float(value)] * n
    elif isinstance(value, str):
        raise ValueError(f"{name} must be a number or a sequence of numbers")
    else:
        try:
            raw = list(value)
        except TypeError:
            raise ValueError(
                f"{name} must be a number or a sequence of numbers") from None
        if any(isinstance(v, bool) for v in raw):
            raise ValueError(f"{name} must be numbers, not booleans")
        try:
            vals = [float(v) for v in raw]
        except (TypeError, ValueError):
            raise ValueError(f"{name} must contain only numbers") from None
    if len(vals) == 1:
        vals = vals * n  # one value broadcasts to every joint
    if len(vals) != n:
        raise ValueError(
            f"{name} needs {n} values or one value (got {len(vals)})")
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"{name} contains non-finite values")
    return vals


def _expand_speed_limits(
    value: float | Sequence[float] | None, n_joints: int
) -> tuple[float, ...] | None:
    """Per-joint joint-follow speed limits (rad/s), or ``None`` when unknown.

    ``None`` selects the 7-joint LiteArm firmware defaults when the joint count
    matches; other joint counts have no default limit.
    """
    if value is None:
        return (
            DEFAULT_MAX_JOINT_SPEED
            if n_joints == len(DEFAULT_MAX_JOINT_SPEED) else None)
    vals = _expand_gains(value, n_joints, "max_joint_speed")
    if not all(v > 0.0 for v in vals):
        raise ValueError("max_joint_speed values must be positive")
    return tuple(vals)


def _peak_joint_speeds(trajectory: Trajectory) -> tuple[float, ...]:
    """Per-joint peak speed (rad/s) of the recorded trajectory at 1x speed.

    Takes the larger of the recorded ``dq`` samples and the adjacent-sample
    secant speed ``|q[i+1] - q[i]| / dt``, so both the velocity feed-forward
    and the interpolated path slope are covered.
    """
    peaks = [0.0] * trajectory.n_joints
    prev = None
    for sample in trajectory.samples:
        for i, v in enumerate(sample.dq):
            if abs(v) > peaks[i]:
                peaks[i] = abs(v)
        if prev is not None:
            span = sample.t - prev.t
            for i, (a, b) in enumerate(zip(prev.q, sample.q)):
                speed = abs(b - a) / span
                if speed > peaks[i]:
                    peaks[i] = speed
        prev = sample
    return tuple(peaks)


def _trackable_speed(
    trajectory: Trajectory, speed_limits: Sequence[float]
) -> tuple[float, int, float, float]:
    """``(max_speed, joint_index, joint_speed, speed_limit)`` at the binding.

    ``max_speed`` is the largest speed factor that keeps every joint's peak
    velocity within its limit (``inf`` for a motionless trajectory); the
    other three fields describe the joint that limits it.
    """
    peaks = _peak_joint_speeds(trajectory)
    max_speed = math.inf
    index = 0
    for i, (peak, limit) in enumerate(zip(peaks, speed_limits)):
        if peak <= 0.0:
            continue
        cap = limit / peak
        if cap < max_speed:
            max_speed, index = cap, i
    return max_speed, index, peaks[index], speed_limits[index]


def max_playback_speed(
    trajectory: Trajectory,
    *,
    max_joint_speed: float | Sequence[float] | None = None,
) -> float:
    """Largest playback speed factor the joint-follow rate limit can track.

    The recorded path is kept: ``speed`` may be raised up to this factor
    without any joint's peak velocity (the larger of the recorded ``dq`` and
    the adjacent-sample secant speed, times ``speed``) exceeding its limit.
    Returns ``math.inf`` when the trajectory has no motion, or when no limit
    is known (the trajectory does not have 7 joints and no ``max_joint_speed``
    was given). Raises ``ValueError`` for an invalid ``max_joint_speed``.
    """
    limits = _expand_speed_limits(max_joint_speed, trajectory.n_joints)
    if limits is None:
        return math.inf
    return _trackable_speed(trajectory, limits)[0]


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


def _check_gripper(
    gripper,
    event_count: int,
    sample_total: int,
    *,
    needs_follow: bool = False,
) -> None:
    """Refuse a gripper-carrying trajectory before the arm moves."""
    if gripper is None:
        if event_count and needs_follow:
            message = ("trajectory has gripper events and a continuous "
                       "gripper channel but no gripper adapter was supplied")
        elif needs_follow:
            message = ("trajectory has a continuous gripper channel but no "
                       "gripper adapter was supplied")
        else:
            message = ("trajectory has gripper events but no gripper adapter "
                       "was supplied")
        raise PlaybackError(
            message,
            stage="precondition",
            event_total=event_count,
            sample_total=sample_total,
        )
    required = []
    if event_count:
        required.extend(GRIPPER_METHODS)
    if needs_follow:
        required.extend(CONTINUOUS_GRIPPER_METHODS)
    missing = [
        name for name in dict.fromkeys(required)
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


def _gripper_rates(trajectory: Trajectory, speed: float) -> tuple[float, ...]:
    """Absolute opening rate (mm/s) of each channel segment at ``speed``."""
    samples = trajectory.gripper_samples
    return tuple(
        abs((b.opening_mm - a.opening_mm) / (b.t - a.t)) * speed
        for a, b in zip(samples, samples[1:])
    )


def _gripper_rate_at(
    times: Sequence[float], rates: Sequence[float], t: float
) -> float:
    """Rate hint for the segment containing ``t``; 0 for a single sample."""
    if not rates:
        return 0.0
    i = min(max(bisect_right(times, t) - 1, 0), len(rates) - 1)
    return rates[i]


def _follow_gripper(
    gripper,
    opening_mm: float,
    rate_mm_s: float,
    *,
    stage: str,
    sample_total: int,
) -> None:
    """Send one continuous gripper target, wrapped as a structured error."""
    try:
        gripper.follow(float(opening_mm), rate_mm_s=float(rate_mm_s))
    except Exception as exc:  # noqa: BLE001 - reported as a playback failure
        raise PlaybackError(
            f"gripper follow failed: {exc}",
            stage=stage,
            sample_total=sample_total,
            cause=exc,
        ) from exc


def _stop_gripper_stream(gripper) -> None:
    """Best-effort stop of the continuous gripper stream.

    Adapters should make ``stop()`` idempotent: it may also be called after an
    event action already stopped the gripper.
    """
    try:
        gripper.stop()
    except Exception as exc:  # noqa: BLE001 - best effort on abort
        log.warning("could not stop the gripper stream: %s", exc)


def _approach_with_gripper(
    arm,
    q: Sequence[float],
    speed: float,
    *,
    gripper,
    opening_mm: float,
    period: float,
    sample_total: int,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> int:
    """Move to the first sample while streaming the gripper's first opening.

    ``movej_sync`` is blocking, so it runs in a worker thread while this
    function keeps the continuous gripper channel alive at the stream rate
    (the channel's first target). Returns the number of ``follow()`` frames
    sent. An approach failure is re-raised after the move finishes, so the arm
    is never left moving after the error surfaces.
    """
    _follow_gripper(
        gripper, opening_mm, 0.0, stage="approach", sample_total=sample_total)
    frames = 1
    outcome: dict[str, BaseException] = {}
    done = threading.Event()

    def worker() -> None:
        try:
            _move_to(arm, q, speed)
        except BaseException as exc:  # noqa: BLE001 - re-raised in the caller
            outcome["error"] = exc
        finally:
            done.set()

    thread = threading.Thread(
        target=worker, daemon=True, name="litearm-approach")
    thread.start()
    try:
        deadline = clock()
        while not done.is_set():
            deadline += period
            now = clock()
            delay = deadline - now
            if delay > 0.0:
                sleep(delay)
            else:
                deadline = now
            if done.is_set():
                break
            _follow_gripper(
                gripper, opening_mm, 0.0,
                stage="approach", sample_total=sample_total)
            frames += 1
    except BaseException:
        thread.join()
        raise
    thread.join()
    error = outcome.get("error")
    if error is not None:
        if not isinstance(error, Exception):
            raise error
        raise PlaybackError(
            f"arm approach failed: {error}",
            stage="approach",
            sample_total=sample_total,
            cause=error,
        ) from error
    return frames


@dataclass
class _HoldCounts:
    """Mutable counters so a stopped hold still reports what was sent."""

    frames: int = 0
    late_ticks: int = 0
    gripper_frames: int = 0


def _hold_stream(
    arm,
    q: Sequence[float],
    kp_vals: Sequence[float],
    kd_vals: Sequence[float],
    *,
    period: float,
    ticks: int | None,
    stage: str,
    sample_total: int,
    check_every: int,
    stop_event,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    gripper=None,
    follow_opening: float | None = None,
    counts: _HoldCounts | None = None,
) -> None:
    """Stream zero-velocity joint-follow frames, optionally holding the gripper.

    ``ticks=None`` holds until ``stop_event`` is set or Ctrl+C. Raises
    ``_StopPlayback``/``KeyboardInterrupt``; ``counts`` keeps the frames that
    were sent before the interruption. A failed ``joint_follow`` is reported
    as a structured ``PlaybackError`` carrying ``stage``.
    """
    if counts is None:
        counts = _HoldCounts()
    zeros = [0.0] * len(q)
    deadline = clock()
    while ticks is None or counts.frames < ticks:
        if _stop_requested(stop_event):
            raise _StopPlayback
        try:
            arm.joint_follow(list(q), zeros, kp_vals, kd_vals)
        except Exception as exc:  # noqa: BLE001 - structured phase failure
            raise PlaybackError(
                f"arm joint_follow failed: {exc}",
                stage=stage,
                sample_total=sample_total,
                cause=exc,
            ) from exc
        counts.frames += 1
        if gripper is not None and follow_opening is not None:
            _follow_gripper(
                gripper, follow_opening, 0.0,
                stage=stage, sample_total=sample_total)
            counts.gripper_frames += 1
        if check_every and counts.frames % check_every == 0:
            _raise_if_faulted(arm, stage=stage, sample_total=sample_total)
        deadline += period
        now = clock()
        delay = deadline - now
        if delay > 0.0:
            sleep(delay)
        else:
            counts.late_ticks += 1
            deadline = now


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
    follow_opening: float | None = None,
) -> int:
    """Hold ``q`` while the adapter executes one event.

    When ``follow_opening`` is given, the continuous gripper channel keeps
    streaming that opening (zero rate) on every arm hold frame. Returns the
    number of gripper ``follow()`` frames sent.
    """
    zeros = [0.0] * len(q)
    outcome: dict[str, BaseException] = {}
    done = threading.Event()
    follow_frames = 0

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
        nonlocal follow_frames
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
        if follow_opening is not None:
            try:
                gripper.follow(follow_opening, rate_mm_s=0.0)
            except Exception as exc:  # noqa: BLE001 - structured event failure
                raise _event_error(
                    event,
                    event_index=event_index,
                    event_total=event_total,
                    sample_total=sample_total,
                    message=(f"gripper follow failed during gripper "
                             f"{event.action}: {exc}"),
                    cause=exc,
                ) from exc
            follow_frames += 1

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
    return follow_frames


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
    hold_mode: str = DEFAULT_HOLD_MODE,
    hold_s: float | None = DEFAULT_HOLD_S,
    gripper=None,
    gripper_timeout_s: float = DEFAULT_GRIPPER_TIMEOUT_S,
    stop_event=None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    disable_after: bool = False,
    fault_check_every: int = 10,
    gravity: Sequence[float] | None = None,
    max_joint_speed: float | Sequence[float] | None = None,
    clamp_speed: bool = False,
) -> PlaybackStats:
    """Stream ``trajectory`` to the arm with ``joint_follow`` at ``rate_hz``.

    Args:
        arm: Connected ``litearm.Arm`` (or a compatible object).
        trajectory: Validated trajectory to play.
        rate_hz: Streaming rate; must be at least 10 Hz (the firmware drops out
            of the servo loop after 0.1 s without a command).
        speed: Playback speed factor (``2.0`` = twice as fast). The timeline
            is compressed, the ``dq`` velocity feed-forward and the continuous
            gripper channel rate are scaled by ``speed``, and discrete gripper
            events fire at the scaled times. Speeds above ``1.0`` are
            preflighted against the joint-follow speed limit: every joint's
            peak trajectory speed times ``speed`` must stay within its limit,
            or :class:`PlaybackError` is raised with ``stage="precondition"``
            (see ``max_joint_speed`` and ``clamp_speed``).
        kp: Position gain, scalar or one value per joint.
        kd: Damping gain, scalar or one value per joint.
        approach: Move to the first sample with ``movej_sync`` before streaming.
        approach_speed: ``speed`` argument (0..1) for the approach move.
        loops: Number of times to play the trajectory.
        hold: Whether to hold at the end. In the default ``"follow"`` mode the
            engine keeps streaming zero-velocity ``joint_follow`` for
            ``hold_s``; in ``"move"`` mode it commands a final ``movej`` to the
            last target. No hold is sent after a fault or failed gripper
            event.
        hold_speed: ``speed`` argument (0..1) for the final hold move; move
            mode only.
        settle_s: In ``hold_mode="move"``, after a clean pass keep streaming
            the last reference with zero velocity for this many seconds before
            the hold move, so the firmware reference and joint velocity
            converge before switching out of joint-follow. ``0`` disables the
            settle window. Ignored in ``hold_mode="follow"``, where the hold
            itself uses the joint-follow loop.
        hold_mode: End-of-playback strategy. ``"follow"`` (default) keeps
            streaming zero-velocity ``joint_follow`` frames at the last
            reference for ``hold_s`` seconds and does not command a hold move,
            avoiding the firmware movej endpoint ringing (issue #7).
            ``"move"`` opts into the legacy settle plus final
            ``movej_sync``/``movej`` hold. In ``"follow"`` mode an
            interruption during streaming still gets the safety hold move; an
            interruption during the follow hold does not.
        hold_s: Duration of the default ``"follow"`` hold in seconds. ``None``
            holds until ``stop_event`` is set or Ctrl+C (a background
            keepalive the caller drives). Must be >= 0; ``0`` skips the hold.
            Ignored in ``"move"`` mode. A finite duration only extends the
            hold: once ``play`` returns, frames stop reaching the firmware,
            its 0.1 s command watchdog drops it into fail-soft position hold
            and the arm can sag under gravity (measured 0.5-1.8 deg on
            firmware Litearm1.14.5). Hosts that must keep the pose pass
            ``None`` and end the keepalive through ``stop_event``, or keep
            sending the final zero-velocity ``joint_follow`` themselves; a
            later firmware ``movej`` instead switches MIT_ALL to MOVE_J and
            trades the sag for a one-off hold offset (~0.8 deg).
        gripper: Optional duck-typed gripper adapter. Event-carrying
            trajectories need blocking ``grasp(force_n)``, ``release()`` and
            ``stop()``; a continuous gripper channel needs
            ``follow(opening_mm, rate_mm_s=...)`` and ``stop()``. Both may
            provide ``check_ready()``. One adapter serves both features.
        gripper_timeout_s: Per-event timeout while waiting for the adapter.
        stop_event: Optional ``threading.Event``; setting it stops playback.
        clock: Monotonic clock, injectable for tests.
        sleep: Sleep function, injectable for tests.
        disable_after: Disable the arm afterwards if this call enabled it.
        fault_check_every: Poll the cached state every N frames; 0 disables.
        gravity: Optional base-frame gravity vector for the mounting; written
            to the firmware (RAM only) before playback starts.
        max_joint_speed: Per-joint joint-follow speed limit in rad/s (scalar
            or one value per joint) used to preflight ``speed > 1``. The
            default is the 7-joint LiteArm firmware table
            (``DEFAULT_MAX_JOINT_SPEED``: ``jf_vel_max``, 0x26 item31) when
            the trajectory has 7 joints; with another joint count no limit is
            known and accelerated playback is not preflighted unless this is
            given. Invalid values raise ``ValueError``. Speeds up to ``1.0``
            are never preflighted.
        clamp_speed: When the requested ``speed > 1`` is not trackable but a
            trackable speed of at least 1x exists, play at the largest
            trackable speed instead of raising :class:`PlaybackError`. The log
            records the clamp and ``PlaybackStats.effective_speed`` reports the
            speed actually used. A recording whose own peak speed exceeds the
            limit at 1x is still refused: the clamp never slows playback below
            real time (speeds up to 1.0 stay exempt from the preflight).

    Returns:
        Playback statistics (``effective_speed`` is the factor actually used).

    Raises:
        PlaybackError: On a joint-count mismatch, an untrackable accelerated
            speed, a faulted arm, a fault reported during playback, a failed
            arm ``joint_follow`` during the hold/settle stream, or a
            failed/unready gripper adapter. Failures carry ``stage`` (and
            structured event fields for gripper actions, or joint-limit
            fields for an accelerated-playback rejection).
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
    if hold_mode not in HOLD_MODES:
        raise ValueError(
            f"hold_mode must be one of {', '.join(HOLD_MODES)} "
            f"(got {hold_mode!r})")
    if hold_s is not None:
        hold_s = float(hold_s)
        if not (math.isfinite(hold_s) and hold_s >= 0.0):
            raise ValueError("hold_s must be a non-negative number or None")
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
    speed_limits = _expand_speed_limits(max_joint_speed, n_joints)

    if _stop_requested(stop_event):
        return PlaybackStats(
            0, 0, 0.0, interrupted=True, effective_speed=speed)

    n_samples = len(trajectory.samples)
    events = tuple(trajectory.events)
    gripper_samples = tuple(trajectory.gripper_samples)
    needs_follow = bool(gripper_samples)

    # Accelerated playback is only safe while the firmware joint-follow slew
    # can follow the reference; otherwise it lags and cuts the taught corners.
    effective_speed = speed
    if speed > 1.0 and speed_limits is not None:
        max_speed, joint_index, joint_speed, speed_limit = _trackable_speed(
            trajectory, speed_limits)
        if speed > max_speed and not math.isclose(
                speed, max_speed, rel_tol=1e-9):
            # Clamping only lowers an accelerated request; it never slows
            # playback below real time, because speeds up to 1.0 are exempt
            # from the preflight (and a tiny clamped speed would stall).
            can_clamp = clamp_speed and (
                max_speed >= 1.0
                or math.isclose(max_speed, 1.0, rel_tol=1e-9))
            if not can_clamp:
                message = (
                    f"speed {speed:.10g}x exceeds the joint-follow speed "
                    f"limit on joint index {joint_index}: peak "
                    f"{joint_speed:.10g} rad/s x {speed:.10g} = "
                    f"{joint_speed * speed:.10g} rad/s > "
                    f"{speed_limit:.10g} rad/s (max safe speed "
                    f"{max_speed:.10g}x)")
                if clamp_speed:
                    message += (
                        "; clamp_speed does not slow playback below 1x "
                        "because the recording itself exceeds the limit")
                raise PlaybackError(
                    message,
                    stage="precondition",
                    sample_total=n_samples,
                    joint_index=joint_index,
                    joint_speed=joint_speed,
                    speed_limit=speed_limit,
                    requested_speed=speed,
                    max_speed=max_speed,
                )
            log.warning(
                "speed %.10gx exceeds the joint-follow speed limit on joint "
                "index %d (max safe speed %.10gx); clamping to %.10gx",
                speed, joint_index, max_speed, max_speed)
            effective_speed = max_speed

    if events or needs_follow:
        _check_gripper(
            gripper, len(events), n_samples, needs_follow=needs_follow)

    period = 1.0 / rate_hz
    t_first = trajectory.samples[0].t
    t_last = trajectory.samples[-1].t
    duration = trajectory.duration
    # Number of ticks including both endpoints; wall-clock jitter must never
    # drop a sample, so the sample phase is driven by the tick index.
    n_ticks = int(math.ceil(duration / effective_speed * rate_hz - 1e-9)) + 1
    settle_ticks = (
        int(math.ceil(settle_s * rate_hz - 1e-9)) if settle_s > 0.0 else 0)
    hold_ticks = (
        None if hold_s is None
        else int(math.ceil(hold_s * rate_hz - 1e-9)))
    check_every = int(fault_check_every)
    events_by_tick = (
        _events_by_tick(
            trajectory, period=period, speed=effective_speed, n_ticks=n_ticks)
        if events else {})
    gripper_times = tuple(s.t for s in gripper_samples)
    gripper_rates = (
        _gripper_rates(trajectory, effective_speed) if needs_follow else ())

    enabled_by_us = False
    frames = 0
    settle_frames = 0
    hold_frames = 0
    gripper_frames = 0
    late_ticks = 0
    sent_frames = 0
    last_target: tuple[float, ...] | None = None
    last_gripper_opening: float | None = None
    interrupted = False
    stream_start: float | None = None
    stream_completed = False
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
                if needs_follow:
                    # Keep the continuous channel alive while the blocking
                    # approach move runs.
                    gripper_frames += _approach_with_gripper(
                        arm,
                        trajectory.samples[0].q,
                        approach_speed,
                        gripper=gripper,
                        opening_mm=(
                            trajectory.gripper_sample_at(t_first).opening_mm),
                        period=period,
                        sample_total=n_samples,
                        clock=clock,
                        sleep=sleep,
                    )
                else:
                    try:
                        _move_to(
                            arm, trajectory.samples[0].q, approach_speed)
                    except Exception as exc:  # noqa: BLE001 - structured phase
                        raise PlaybackError(
                            f"arm approach failed: {exc}",
                            stage="approach",
                            sample_total=n_samples,
                            cause=exc,
                        ) from exc
            stream_start = clock()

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
                                tick * period * effective_speed, duration)
                        sample = trajectory.sample_at(traj_t)
                        last_target = sample.q
                        follow_rate = 0.0
                        if needs_follow:
                            last_gripper_opening = (
                                trajectory.gripper_sample_at(traj_t).opening_mm)
                            follow_rate = _gripper_rate_at(
                                gripper_times, gripper_rates, traj_t)
                        tick_events = events_by_tick.get(tick)
                        if tick_events:
                            for event_index, event in tick_events:
                                gripper_frames += _run_gripper_event(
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
                                    follow_opening=(
                                        last_gripper_opening
                                        if needs_follow else None),
                                )
                            # The event pause must not become tick debt.
                            deadline = clock()
                        try:
                            arm.joint_follow(
                                list(sample.q),
                                [v * effective_speed for v in sample.dq],
                                kp_vals,
                                kd_vals,
                            )
                        except Exception as exc:  # noqa: BLE001 - structured
                            raise PlaybackError(
                                f"arm joint_follow failed: {exc}",
                                stage="stream",
                                sample_total=n_samples,
                                cause=exc,
                            ) from exc
                        frames += 1
                        sent_frames += 1
                        if needs_follow:
                            _follow_gripper(
                                gripper,
                                last_gripper_opening,
                                follow_rate,
                                stage="stream",
                                sample_total=n_samples,
                            )
                            gripper_frames += 1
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
                if needs_follow:
                    _stop_gripper_stream(gripper)

            if stream_completed and hold and last_target is not None:
                if hold_mode == "follow":
                    # Keep the servo loop alive instead of switching to a
                    # firmware move, which rings under gravity (issue #7).
                    counts = _HoldCounts()
                    try:
                        _hold_stream(
                            arm,
                            last_target,
                            kp_vals,
                            kd_vals,
                            period=period,
                            ticks=hold_ticks,
                            stage="hold",
                            sample_total=n_samples,
                            check_every=check_every,
                            stop_event=stop_event,
                            clock=clock,
                            sleep=sleep,
                            gripper=gripper if needs_follow else None,
                            follow_opening=last_gripper_opening,
                            counts=counts,
                        )
                    except (_StopPlayback, KeyboardInterrupt):
                        interrupted = True
                        if needs_follow:
                            _stop_gripper_stream(gripper)
                    hold_frames += counts.frames
                    late_ticks += counts.late_ticks
                    gripper_frames += counts.gripper_frames
                elif settle_ticks:
                    counts = _HoldCounts()
                    try:
                        _hold_stream(
                            arm,
                            last_target,
                            kp_vals,
                            kd_vals,
                            period=period,
                            ticks=settle_ticks,
                            stage="settle",
                            sample_total=n_samples,
                            check_every=check_every,
                            stop_event=stop_event,
                            clock=clock,
                            sleep=sleep,
                            gripper=gripper if needs_follow else None,
                            follow_opening=last_gripper_opening,
                            counts=counts,
                        )
                    except (_StopPlayback, KeyboardInterrupt):
                        interrupted = True
                        if needs_follow:
                            _stop_gripper_stream(gripper)
                    settle_frames += counts.frames
                    late_ticks += counts.late_ticks
                    gripper_frames += counts.gripper_frames
    except BaseException:
        failed = True
        if needs_follow:
            _stop_gripper_stream(gripper)
        raise
    finally:
        elapsed = clock() - stream_start if stream_start is not None else 0.0
        if hold and last_target is not None and not failed:
            if hold_mode == "follow" and stream_completed:
                # The joint-follow hold already handed off; a movej here
                # would reintroduce the endpoint ringing.
                pass
            else:
                try:
                    _move_to(arm, last_target, hold_speed)
                except Exception as exc:  # noqa: BLE001 - best effort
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
        hold_frames=hold_frames,
        gripper_frames=gripper_frames,
        effective_speed=effective_speed,
    )
