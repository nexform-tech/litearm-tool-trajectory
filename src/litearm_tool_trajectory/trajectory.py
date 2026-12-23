"""Trajectory data model, JSONL persistence, and time-based resampling.

A trajectory file is JSON Lines: one metadata object, one object per joint
sample, and optional gripper records (discrete events and a continuous
opening/force channel). Times are seconds relative to the first joint sample
of the recording.
"""

from __future__ import annotations

import json
import math
import os
from bisect import bisect_right
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

FORMAT_NAME = "litearm-tool-trajectory"
#: Version 1 files hold joint samples only. Version 2 adds optional discrete
#: gripper event records; version 3 adds an optional continuous gripper
#: opening/force channel. Files are written with the lowest version that can
#: represent their contents.
LEGACY_FORMAT_VERSION = 1
EVENTS_FORMAT_VERSION = 2
GRIPPER_CHANNEL_FORMAT_VERSION = 3
FORMAT_VERSION = GRIPPER_CHANNEL_FORMAT_VERSION

GRIPPER_ACTIONS = ("grasp", "release")
MAX_GRIPPER_EVENTS = 1000
MAX_GRASP_FORCE_N = 40.0


class TrajectoryFormatError(ValueError):
    """Raised when a trajectory file or a trajectory object is malformed."""


@dataclass(frozen=True)
class Sample:
    """One joint-state sample.

    Attributes:
        t: Time in seconds, relative to the first sample of the trajectory.
        q: Joint positions in radians.
        dq: Joint velocities in radians per second.
    """

    t: float
    q: tuple[float, ...]
    dq: tuple[float, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "t", float(self.t))
        object.__setattr__(self, "q", tuple(float(v) for v in self.q))
        object.__setattr__(self, "dq", tuple(float(v) for v in self.dq))


@dataclass(frozen=True)
class GripperSample:
    """One sample of the continuous gripper channel.

    Attributes:
        t: Time in seconds, relative to the first joint sample.
        opening_mm: Gripper opening in millimetres, >= 0.
        force_n: Measured gripper force in newtons, >= 0, or ``None`` when the
            capture did not record a force.
    """

    t: float
    opening_mm: float
    force_n: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "t", float(self.t))
        object.__setattr__(self, "opening_mm", float(self.opening_mm))
        if self.force_n is not None:
            object.__setattr__(self, "force_n", float(self.force_n))


@dataclass(frozen=True)
class GripperEvent:
    """A discrete gripper action attached to one trajectory sample.

    Attributes:
        sample_index: 0-based index into ``Trajectory.samples``.
        action: ``"grasp"`` (force-limited close) or ``"release"`` (open).
        force_n: Grasp force in newtons, 0..40 N; 0 is a plain close. Release
            events have no force (``None``).
    """

    sample_index: int
    action: str
    force_n: float | None = None


def _event_values(event, index: int) -> tuple:
    """Normalize a GripperEvent or mapping into raw field values."""
    if isinstance(event, GripperEvent):
        return event.sample_index, event.action, event.force_n
    if isinstance(event, Mapping):
        if "sample_index" in event and "sampleIndex" in event:
            raise TrajectoryFormatError(
                f"event {index} has both sample_index and sampleIndex")
        if "force_n" in event and "forceN" in event:
            raise TrajectoryFormatError(
                f"event {index} has both force_n and forceN")
        return (
            event.get("sample_index", event.get("sampleIndex")),
            event.get("action"),
            event.get("force_n", event.get("forceN")),
        )
    raise TrajectoryFormatError(
        f"event {index} must be a GripperEvent or a mapping")


def validate_events(
    events: Sequence[GripperEvent | Mapping],
    n_samples: int,
) -> tuple[GripperEvent, ...]:
    """Validate and normalize gripper events against ``n_samples``.

    Accepts ``GripperEvent`` objects or mappings using either snake_case
    (``sample_index``/``force_n``) or JSON-style (``sampleIndex``/``forceN``)
    keys. Events are sorted stably by sample index. A grasp needs a finite
    force in 0..40 N; a release must not carry a force. Repeating the same
    action at the same sample index is rejected.

    Raises:
        TrajectoryFormatError: If any event is malformed.
    """
    if isinstance(events, (str, bytes)) or events is None:
        raise TrajectoryFormatError("events must be a sequence")
    try:
        events = tuple(events)
    except TypeError as exc:
        raise TrajectoryFormatError("events must be a sequence") from exc
    if len(events) > MAX_GRIPPER_EVENTS:
        raise TrajectoryFormatError(
            f"too many gripper events ({len(events)} > {MAX_GRIPPER_EVENTS})")
    try:
        n_samples = int(n_samples)
    except (TypeError, ValueError) as exc:
        raise TrajectoryFormatError(
            f"n_samples must be an integer (got {n_samples!r})") from exc

    normalized: list[GripperEvent] = []
    seen: set[tuple[int, str]] = set()
    for i, raw in enumerate(events):
        sample_index, action, force_n = _event_values(raw, i)
        if isinstance(sample_index, bool):
            raise TrajectoryFormatError(
                f"event {i}: sample_index must be an integer "
                f"(got {sample_index!r})")
        if isinstance(sample_index, float):
            if not (math.isfinite(sample_index) and sample_index.is_integer()):
                raise TrajectoryFormatError(
                    f"event {i}: sample_index must be an integer "
                    f"(got {sample_index!r})")
            sample_index = int(sample_index)
        if not isinstance(sample_index, int):
            raise TrajectoryFormatError(
                f"event {i}: sample_index must be an integer "
                f"(got {sample_index!r})")
        if not 0 <= sample_index < n_samples:
            raise TrajectoryFormatError(
                f"event {i}: sample_index {sample_index} is outside "
                f"0..{n_samples - 1}")
        if action not in GRIPPER_ACTIONS:
            raise TrajectoryFormatError(
                f"event {i}: action must be 'grasp' or 'release' "
                f"(got {action!r})")

        force: float | None = None
        if action == "grasp":
            if force_n is None:
                raise TrajectoryFormatError(
                    f"event {i}: grasp needs a force_n")
            if isinstance(force_n, bool) or not isinstance(force_n, (int, float)):
                raise TrajectoryFormatError(
                    f"event {i}: force_n must be a number (got {force_n!r})")
            force = float(force_n)
            if not (math.isfinite(force)
                    and 0.0 <= force <= MAX_GRASP_FORCE_N):
                raise TrajectoryFormatError(
                    f"event {i}: force_n must be within "
                    f"0..{MAX_GRASP_FORCE_N:g} N (got {force_n!r})")
        elif force_n is not None:
            raise TrajectoryFormatError(
                f"event {i}: release does not take a force_n")

        key = (sample_index, action)
        if key in seen:
            raise TrajectoryFormatError(
                f"event {i}: duplicate {action!r} at sample index "
                f"{sample_index}")
        seen.add(key)
        normalized.append(GripperEvent(sample_index, action, force))

    normalized.sort(key=lambda e: e.sample_index)
    return tuple(normalized)


def _gripper_values(sample, index: int) -> tuple:
    """Normalize a GripperSample or mapping into raw field values."""
    if isinstance(sample, GripperSample):
        return sample.t, sample.opening_mm, sample.force_n
    if isinstance(sample, Mapping):
        if "opening_mm" in sample and "openingMm" in sample:
            raise TrajectoryFormatError(
                f"gripper sample {index} has both opening_mm and openingMm")
        if "force_n" in sample and "forceN" in sample:
            raise TrajectoryFormatError(
                f"gripper sample {index} has both force_n and forceN")
        return (
            sample.get("t"),
            sample.get("opening_mm", sample.get("openingMm")),
            sample.get("force_n", sample.get("forceN")),
        )
    raise TrajectoryFormatError(
        f"gripper sample {index} must be a GripperSample or a mapping")


def _finite_number(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TrajectoryFormatError(
            f"{label} must be a number (got {value!r})")
    number = float(value)
    if not math.isfinite(number):
        raise TrajectoryFormatError(
            f"{label} must be finite (got {value!r})")
    return number


def validate_gripper_samples(
    samples: Sequence[GripperSample | Mapping],
    t_first: float,
    t_last: float,
) -> tuple[GripperSample, ...]:
    """Validate and normalize the continuous gripper channel.

    Accepts ``GripperSample`` objects or mappings using either snake_case
    (``opening_mm``/``force_n``) or JSON-style (``openingMm``/``forceN``) keys.
    Times must be finite, strictly increasing and inside the joint-sample
    range ``t_first..t_last``; opening and force must be finite and >= 0.
    Unlike events, out-of-order samples are rejected instead of sorted so a
    drifting host clock cannot silently reorder the captured curve.

    Raises:
        TrajectoryFormatError: If any sample is malformed.
    """
    if isinstance(samples, (str, bytes)) or samples is None:
        raise TrajectoryFormatError("gripper samples must be a sequence")
    try:
        samples = tuple(samples)
    except TypeError as exc:
        raise TrajectoryFormatError(
            "gripper samples must be a sequence") from exc
    t_first = float(t_first)
    t_last = float(t_last)

    normalized: list[GripperSample] = []
    prev = -math.inf
    for i, raw in enumerate(samples):
        t, opening, force_n = _gripper_values(raw, i)
        t = _finite_number(t, f"gripper sample {i}: t")
        opening = _finite_number(
            opening, f"gripper sample {i}: opening_mm")
        if opening < 0.0:
            raise TrajectoryFormatError(
                f"gripper sample {i}: opening_mm must be >= 0 "
                f"(got {opening!r})")
        force: float | None = None
        if force_n is not None:
            force = _finite_number(force_n, f"gripper sample {i}: force_n")
            if force < 0.0:
                raise TrajectoryFormatError(
                    f"gripper sample {i}: force_n must be >= 0 "
                    f"(got {force!r})")
        if not t_first <= t <= t_last:
            raise TrajectoryFormatError(
                f"gripper sample {i}: t {t!r} is outside the trajectory "
                f"duration {t_first!r}..{t_last!r}")
        if t <= prev:
            raise TrajectoryFormatError(
                f"gripper sample times must be strictly increasing "
                f"(sample {i})")
        prev = t
        normalized.append(GripperSample(t, opening, force))
    return tuple(normalized)


@dataclass
class Trajectory:
    """An ordered, strictly time-increasing list of joint-state samples.

    The constructor validates the samples, optional gripper events and the
    optional continuous gripper channel, so a ``Trajectory`` instance is
    always safe to play back: joint counts match, values are finite, times are
    strictly increasing, events reference valid sample indices, and gripper
    samples lie on the same clock as the joint samples.
    """

    samples: Sequence[Sample]
    n_joints: int
    source: str = "unknown"
    rate_hz: float | None = None
    created: str | None = None
    firmware: str | None = None
    version: int | None = None
    events: Sequence[GripperEvent | Mapping] = ()
    gripper_samples: Sequence[GripperSample | Mapping] = ()
    _times: tuple[float, ...] = field(init=False, repr=False, compare=False)
    _gripper_times: tuple[float, ...] = field(
        init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        self.samples = tuple(self.samples)
        if not self.samples:
            raise TrajectoryFormatError("trajectory has no samples")
        try:
            n_joints = int(self.n_joints)
        except (TypeError, ValueError) as exc:
            raise TrajectoryFormatError(
                f"n_joints must be an integer (got {self.n_joints!r})") from exc
        if (isinstance(self.n_joints, bool) or n_joints != self.n_joints
                or n_joints <= 0):
            raise TrajectoryFormatError(
                f"n_joints must be a positive integer "
                f"(got {self.n_joints!r})")
        self.n_joints = n_joints
        if self.rate_hz is not None:
            try:
                rate = float(self.rate_hz)
            except (TypeError, ValueError) as exc:
                raise TrajectoryFormatError(
                    f"rate_hz must be a number (got {self.rate_hz!r})") from exc
            if not (math.isfinite(rate) and rate > 0.0):
                raise TrajectoryFormatError(
                    f"invalid rate_hz {self.rate_hz!r}")
            self.rate_hz = rate
        prev = -math.inf
        for i, smp in enumerate(self.samples):
            if not isinstance(smp, Sample):
                raise TrajectoryFormatError(f"sample {i} is not a Sample")
            if len(smp.q) != self.n_joints or len(smp.dq) != self.n_joints:
                raise TrajectoryFormatError(
                    f"sample {i} has {len(smp.q)} positions / {len(smp.dq)} "
                    f"velocities, expected {self.n_joints}")
            if not (math.isfinite(smp.t)
                    and all(map(math.isfinite, smp.q))
                    and all(map(math.isfinite, smp.dq))):
                raise TrajectoryFormatError(
                    f"sample {i} contains non-finite values")
            if smp.t <= prev:
                raise TrajectoryFormatError(
                    f"sample times must be strictly increasing (sample {i})")
            prev = smp.t
        self._times = tuple(s.t for s in self.samples)
        self.events = validate_events(self.events, len(self.samples))
        self.gripper_samples = validate_gripper_samples(
            self.gripper_samples, self._times[0], self._times[-1])
        self._gripper_times = tuple(s.t for s in self.gripper_samples)

        if self.gripper_samples:
            required_version = GRIPPER_CHANNEL_FORMAT_VERSION
        elif self.events:
            required_version = EVENTS_FORMAT_VERSION
        else:
            required_version = LEGACY_FORMAT_VERSION
        if self.version is None:
            version = required_version
        else:
            try:
                version = int(self.version)
            except (TypeError, ValueError) as exc:
                raise TrajectoryFormatError(
                    f"version must be an integer (got {self.version!r})") from exc
            if (isinstance(self.version, bool) or version != self.version
                    or not 1 <= version <= FORMAT_VERSION):
                raise TrajectoryFormatError(
                    f"unsupported format version {self.version!r} "
                    f"(supported: 1..{FORMAT_VERSION})")
            if version < required_version:
                if self.gripper_samples:
                    raise TrajectoryFormatError(
                        f"gripper samples require format version "
                        f"{GRIPPER_CHANNEL_FORMAT_VERSION}")
                raise TrajectoryFormatError(
                    f"gripper events require format version "
                    f"{EVENTS_FORMAT_VERSION}")
        self.version = version

    def with_events(
        self, events: Sequence[GripperEvent | Mapping]
    ) -> "Trajectory":
        """Return a copy carrying ``events``, validated against these samples.

        The format version is chosen automatically (version 2 when events are
        present, version 3 when a gripper channel is also attached). Recording
        only returns joint samples; hosts attach events captured alongside a
        recording through this method.
        """
        return Trajectory(
            samples=self.samples,
            n_joints=self.n_joints,
            source=self.source,
            rate_hz=self.rate_hz,
            created=self.created,
            firmware=self.firmware,
            events=events,
            gripper_samples=self.gripper_samples,
        )

    def with_gripper_samples(
        self, samples: Sequence[GripperSample | Mapping]
    ) -> "Trajectory":
        """Return a copy carrying a continuous gripper channel.

        The samples share this trajectory's clock and must lie inside its
        duration. The format version is chosen automatically (version 3).
        ``record(on_sample=...)`` lets a host capture this channel on the same
        timestamps.
        """
        return Trajectory(
            samples=self.samples,
            n_joints=self.n_joints,
            source=self.source,
            rate_hz=self.rate_hz,
            created=self.created,
            firmware=self.firmware,
            events=self.events,
            gripper_samples=samples,
        )

    def __len__(self) -> int:
        return len(self.samples)

    @property
    def duration(self) -> float:
        """Seconds from the first to the last sample."""
        return self.samples[-1].t - self.samples[0].t

    @property
    def measured_rate_hz(self) -> float | None:
        """Average sample rate implied by the timestamps, or None."""
        if len(self.samples) < 2 or self.duration <= 0.0:
            return None
        return (len(self.samples) - 1) / self.duration

    def sample_at(self, t: float) -> Sample:
        """Return the sample (linearly interpolated) at trajectory time ``t``.

        Times outside the recorded range clamp to the first/last sample.
        """
        t = float(t)
        first = self.samples[0]
        last = self.samples[-1]
        if t <= first.t:
            return first
        if t >= last.t:
            return last
        i = bisect_right(self._times, t) - 1
        a = self.samples[i]
        b = self.samples[i + 1]
        span = b.t - a.t
        if span <= 0.0:  # unreachable: times are strictly increasing
            return b
        alpha = (t - a.t) / span
        return Sample(
            t=t,
            q=tuple(x + (y - x) * alpha for x, y in zip(a.q, b.q)),
            dq=tuple(x + (y - x) * alpha for x, y in zip(a.dq, b.dq)),
        )

    def gripper_sample_at(self, t: float) -> GripperSample | None:
        """Return the interpolated gripper sample at trajectory time ``t``.

        Times outside the channel clamp to the first/last gripper sample. The
        force is interpolated only when both endpoints carry one; otherwise it
        is ``None``. Returns ``None`` when the trajectory has no gripper
        channel.
        """
        if not self.gripper_samples:
            return None
        t = float(t)
        first = self.gripper_samples[0]
        last = self.gripper_samples[-1]
        if t <= first.t:
            return first
        if t >= last.t:
            return last
        i = bisect_right(self._gripper_times, t) - 1
        a = self.gripper_samples[i]
        b = self.gripper_samples[i + 1]
        span = b.t - a.t
        if span <= 0.0:  # unreachable: times are strictly increasing
            return b
        alpha = (t - a.t) / span
        opening = a.opening_mm + (b.opening_mm - a.opening_mm) * alpha
        force: float | None = None
        if a.force_n is not None and b.force_n is not None:
            force = a.force_n + (b.force_n - a.force_n) * alpha
        return GripperSample(t=t, opening_mm=opening, force_n=force)

    def save(self, path: str | Path) -> None:
        """Write the trajectory as JSON Lines (atomically via a temp file)."""
        path = Path(path)
        meta = {
            "type": "meta",
            "format": FORMAT_NAME,
            "version": self.version,
            "n_joints": self.n_joints,
            "rate_hz": self.rate_hz,
            "source": self.source,
            "created": self.created,
            "firmware": self.firmware,
        }
        tmp = path.with_name(path.name + ".tmp")
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                f.write(json.dumps(meta, ensure_ascii=False,
                                   allow_nan=False) + "\n")
                for s in self.samples:
                    row = {
                        "type": "sample",
                        "t": s.t,
                        "q": list(s.q),
                        "dq": list(s.dq),
                    }
                    f.write(json.dumps(row, allow_nan=False) + "\n")
                for event in self.events:
                    row = {
                        "type": "event",
                        "sampleIndex": event.sample_index,
                        "action": event.action,
                    }
                    if event.force_n is not None:
                        row["forceN"] = event.force_n
                    f.write(json.dumps(row, allow_nan=False) + "\n")
                for sample in self.gripper_samples:
                    row = {
                        "type": "gripper",
                        "t": sample.t,
                        "openingMm": sample.opening_mm,
                    }
                    if sample.force_n is not None:
                        row["forceN"] = sample.force_n
                    f.write(json.dumps(row, allow_nan=False) + "\n")
            os.replace(tmp, path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise

    @classmethod
    def load(cls, path: str | Path) -> "Trajectory":
        """Read a JSON Lines trajectory written by :meth:`save`."""
        path = Path(path)
        meta: dict | None = None
        samples: list[Sample] = []
        events: list[GripperEvent] = []
        gripper_samples: list[GripperSample] = []
        with open(path, "r", encoding="utf-8") as f:
            for lineno, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue
                try:
                    row = json.loads(line)
                except json.JSONDecodeError as exc:
                    raise TrajectoryFormatError(
                        f"{path}:{lineno}: invalid JSON: {exc}") from exc
                if not isinstance(row, dict):
                    raise TrajectoryFormatError(
                        f"{path}:{lineno}: expected a JSON object")
                kind = row.get("type")
                if kind == "meta":
                    if meta is not None:
                        raise TrajectoryFormatError(
                            f"{path}:{lineno}: duplicate metadata line")
                    meta = row
                elif kind == "sample":
                    samples.append(cls._parse_sample(row, path, lineno))
                elif kind == "event":
                    events.append(cls._parse_event(row, path, lineno))
                elif kind == "gripper":
                    gripper_samples.append(
                        cls._parse_gripper_sample(row, path, lineno))
                else:
                    raise TrajectoryFormatError(
                        f"{path}:{lineno}: unknown record type {kind!r}")
        if meta is None:
            raise TrajectoryFormatError(f"{path}: missing metadata line")
        fmt = meta.get("format")
        if fmt is not None and fmt != FORMAT_NAME:
            raise TrajectoryFormatError(
                f"{path}: unsupported format {fmt!r} (expected {FORMAT_NAME!r})")
        raw_version = meta.get("version", LEGACY_FORMAT_VERSION)
        if (isinstance(raw_version, bool)
                or not isinstance(raw_version, (int, float))
                or int(raw_version) != raw_version):
            raise TrajectoryFormatError(
                f"{path}: version must be an integer (got {raw_version!r})")
        version = int(raw_version)
        if not 1 <= version <= FORMAT_VERSION:
            raise TrajectoryFormatError(
                f"{path}: unsupported format version {version} "
                f"(supported: 1..{FORMAT_VERSION})")
        if events and version < EVENTS_FORMAT_VERSION:
            raise TrajectoryFormatError(
                f"{path}: event records require format version "
                f"{EVENTS_FORMAT_VERSION} (file version is {version})")
        if gripper_samples and version < GRIPPER_CHANNEL_FORMAT_VERSION:
            raise TrajectoryFormatError(
                f"{path}: gripper records require format version "
                f"{GRIPPER_CHANNEL_FORMAT_VERSION} "
                f"(file version is {version})")
        try:
            n_joints = int(meta["n_joints"])
        except (KeyError, TypeError, ValueError) as exc:
            raise TrajectoryFormatError(
                f"{path}: metadata needs an integer n_joints") from exc
        raw_rate = meta.get("rate_hz")
        if raw_rate is not None:
            try:
                rate = float(raw_rate)
            except (TypeError, ValueError) as exc:
                raise TrajectoryFormatError(
                    f"{path}: invalid rate_hz {raw_rate!r}") from exc
            if not (math.isfinite(rate) and rate > 0.0):
                raise TrajectoryFormatError(
                    f"{path}: invalid rate_hz {raw_rate!r}")
        else:
            rate = None
        try:
            events = validate_events(events, len(samples))
        except TrajectoryFormatError as exc:
            raise TrajectoryFormatError(f"{path}: {exc}") from exc
        try:
            if gripper_samples and not samples:
                raise TrajectoryFormatError(
                    "gripper records require joint samples")
            gripper_samples = validate_gripper_samples(
                gripper_samples,
                samples[0].t if samples else 0.0,
                samples[-1].t if samples else 0.0,
            )
        except TrajectoryFormatError as exc:
            raise TrajectoryFormatError(f"{path}: {exc}") from exc
        return cls(
            samples=samples,
            n_joints=n_joints,
            source=str(meta.get("source") or "unknown"),
            rate_hz=rate,
            created=meta.get("created"),
            firmware=meta.get("firmware"),
            version=version,
            events=events,
            gripper_samples=gripper_samples,
        )

    @staticmethod
    def _numbers(value, where: str, name: str) -> tuple[float, ...]:
        """Parse a JSON array of numbers; reject strings, objects and bools."""
        if not isinstance(value, list):
            raise TrajectoryFormatError(
                f"{where}: sample {name} must be a JSON array")
        out = []
        for v in value:
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise TrajectoryFormatError(
                    f"{where}: sample {name} must contain only numbers")
            out.append(float(v))
        return tuple(out)

    @staticmethod
    def _parse_sample(row: dict, path: Path, lineno: int) -> Sample:
        where = f"{path}:{lineno}"
        t = row.get("t")
        if isinstance(t, bool) or not isinstance(t, (int, float)):
            raise TrajectoryFormatError(
                f"{where}: sample needs a numeric t")
        q = Trajectory._numbers(row.get("q"), where, "q")
        raw_dq = row.get("dq")
        if raw_dq is None:
            dq = tuple(0.0 for _ in q)
        else:
            dq = Trajectory._numbers(raw_dq, where, "dq")
        return Sample(t=float(t), q=q, dq=dq)

    @staticmethod
    def _parse_event(row: dict, path: Path, lineno: int) -> GripperEvent:
        where = f"{path}:{lineno}"
        if "sampleIndex" in row and "sample_index" in row:
            raise TrajectoryFormatError(
                f"{where}: event has both sampleIndex and sample_index")
        if "forceN" in row and "force_n" in row:
            raise TrajectoryFormatError(
                f"{where}: event has both forceN and force_n")
        raw_index = row.get("sampleIndex", row.get("sample_index"))
        if isinstance(raw_index, bool) or not isinstance(
                raw_index, (int, float)):
            raise TrajectoryFormatError(
                f"{where}: event needs an integer sampleIndex")
        if isinstance(raw_index, float):
            if not (math.isfinite(raw_index) and raw_index.is_integer()):
                raise TrajectoryFormatError(
                    f"{where}: event sampleIndex must be an integer")
            raw_index = int(raw_index)
        action = row.get("action")
        if action not in GRIPPER_ACTIONS:
            raise TrajectoryFormatError(
                f"{where}: event action must be 'grasp' or 'release'")
        raw_force = row.get("forceN", row.get("force_n"))
        force: float | None = None
        if raw_force is not None:
            if isinstance(raw_force, bool) or not isinstance(
                    raw_force, (int, float)):
                raise TrajectoryFormatError(
                    f"{where}: event forceN must be a number")
            force = float(raw_force)
        return GripperEvent(int(raw_index), action, force)

    @staticmethod
    def _parse_gripper_sample(
            row: dict, path: Path, lineno: int) -> GripperSample:
        where = f"{path}:{lineno}"
        if "openingMm" in row and "opening_mm" in row:
            raise TrajectoryFormatError(
                f"{where}: gripper record has both openingMm and opening_mm")
        if "forceN" in row and "force_n" in row:
            raise TrajectoryFormatError(
                f"{where}: gripper record has both forceN and force_n")
        t = row.get("t")
        if isinstance(t, bool) or not isinstance(t, (int, float)):
            raise TrajectoryFormatError(
                f"{where}: gripper record needs a numeric t")
        opening = row.get("openingMm", row.get("opening_mm"))
        if isinstance(opening, bool) or not isinstance(opening, (int, float)):
            raise TrajectoryFormatError(
                f"{where}: gripper record needs a numeric openingMm")
        raw_force = row.get("forceN", row.get("force_n"))
        force: float | None = None
        if raw_force is not None:
            if isinstance(raw_force, bool) or not isinstance(
                    raw_force, (int, float)):
                raise TrajectoryFormatError(
                    f"{where}: gripper record forceN must be a number")
            force = float(raw_force)
        return GripperSample(float(t), float(opening), force)
