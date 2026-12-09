"""Trajectory data model, JSONL persistence, and time-based resampling.

A trajectory file is JSON Lines: one metadata object followed by one object per
sample. Times are seconds relative to the first sample of the recording.
"""

from __future__ import annotations

import json
import math
import os
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

FORMAT_NAME = "litearm-tool-trajectory"
FORMAT_VERSION = 1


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


@dataclass
class Trajectory:
    """An ordered, strictly time-increasing list of joint-state samples.

    The constructor validates the samples, so a ``Trajectory`` instance is
    always safe to play back: joint counts match, values are finite, and times
    are strictly increasing.
    """

    samples: Sequence[Sample]
    n_joints: int
    source: str = "unknown"
    rate_hz: float | None = None
    created: str | None = None
    firmware: str | None = None
    version: int = FORMAT_VERSION
    _times: tuple[float, ...] = field(init=False, repr=False, compare=False)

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
        self.version = version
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
                else:
                    raise TrajectoryFormatError(
                        f"{path}:{lineno}: unknown record type {kind!r}")
        if meta is None:
            raise TrajectoryFormatError(f"{path}: missing metadata line")
        fmt = meta.get("format")
        if fmt is not None and fmt != FORMAT_NAME:
            raise TrajectoryFormatError(
                f"{path}: unsupported format {fmt!r} (expected {FORMAT_NAME!r})")
        raw_version = meta.get("version", FORMAT_VERSION)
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
        return cls(
            samples=samples,
            n_joints=n_joints,
            source=str(meta.get("source") or "unknown"),
            rate_hz=rate,
            created=meta.get("created"),
            firmware=meta.get("firmware"),
            version=version,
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
