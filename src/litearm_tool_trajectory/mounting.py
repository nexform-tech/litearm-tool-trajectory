"""Mounting orientation expressed as a base-frame gravity vector.

The firmware computes gravity feed-forward from a three-component gravity
vector in the base frame, written through ``Arm.set_gravity_vector()``. An
upright arm uses ``(0, 0, -g)``; a wall or ceiling mount rotates that vector
into the base frame. The value lives in RAM only — this module never writes
flash.

A default vector can be persisted in a small JSON config so every record/play
run applies the same mounting; ``--mount`` / ``--gravity`` override it.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Sequence

#: Standard gravity in m/s². The SDK does not document the firmware unit; check
#: the read-back value on a real arm if the compensation magnitude looks off.
STANDARD_GRAVITY = 9.81

MOUNT_PRESETS: dict[str, tuple[float, float, float]] = {
    "upright": (0.0, 0.0, -STANDARD_GRAVITY),
    "inverted": (0.0, 0.0, STANDARD_GRAVITY),
    "ceiling": (0.0, 0.0, STANDARD_GRAVITY),
}


class MountingError(ValueError):
    """Raised when a mounting vector is invalid or cannot be applied."""


def validate_gravity(value: Sequence[float]) -> tuple[float, float, float]:
    """Return a validated three-component gravity vector."""
    try:
        vals = tuple(float(v) for v in value)
    except (TypeError, ValueError):
        raise MountingError(f"gravity must be a 3-number vector (got {value!r})") from None
    if len(vals) != 3:
        raise MountingError(f"gravity needs 3 values (got {len(vals)})")
    if not all(math.isfinite(v) for v in vals):
        raise MountingError(f"gravity contains non-finite values: {value!r}")
    if all(v == 0.0 for v in vals):
        raise MountingError("gravity vector must be nonzero")
    return vals


def parse_gravity(text: str) -> tuple[float, float, float]:
    """Parse ``"gx,gy,gz"`` (commas or spaces)."""
    parts = text.replace(",", " ").split()
    if len(parts) != 3:
        raise MountingError(
            f"gravity needs gx,gy,gz (got {text!r})")
    try:
        vals = tuple(float(p) for p in parts)
    except ValueError:
        raise MountingError(f"invalid gravity vector: {text!r}") from None
    return validate_gravity(vals)


def gravity_for_mount(name: str) -> tuple[float, float, float]:
    """Map a preset name (``upright`` / ``inverted`` / ``ceiling``)."""
    key = str(name).strip().lower()
    try:
        return MOUNT_PRESETS[key]
    except KeyError:
        raise MountingError(
            f"unknown mount {name!r} (choose {', '.join(sorted(MOUNT_PRESETS))})"
        ) from None


def apply_gravity(arm, gravity: Sequence[float]) -> None:
    """Write the gravity vector to the firmware (RAM only)."""
    g = validate_gravity(gravity)
    setter = getattr(arm, "set_gravity_vector", None)
    if setter is None:
        raise MountingError(
            "the installed litearm SDK has no Arm.set_gravity_vector; "
            "a litearm-python 2.x install is required")
    setter(list(g))


def config_path() -> Path:
    """Default config path (``$LITEARM_TOOL_TRAJECTORY_CONFIG`` overrides)."""
    env = os.environ.get("LITEARM_TOOL_TRAJECTORY_CONFIG")
    if env:
        return Path(env).expanduser()
    base = os.environ.get("XDG_CONFIG_HOME") or "~/.config"
    return Path(base).expanduser() / "litearm-tool-trajectory" / "config.json"


def load_config_gravity(path: str | Path | None = None) -> tuple[float, float, float] | None:
    """Read the configured default gravity vector, or ``None`` if unset."""
    p = Path(path) if path is not None else config_path()
    try:
        raw = p.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise MountingError(f"{p}: invalid JSON: {exc}") from exc
    if not isinstance(data, dict) or "gravity" not in data:
        raise MountingError(f'{p}: expected {{"gravity": [gx, gy, gz]}}')
    return validate_gravity(data["gravity"])


def save_config_gravity(
    gravity: Sequence[float], path: str | Path | None = None
) -> Path:
    """Persist the default gravity vector (atomic write); returns the path."""
    g = validate_gravity(gravity)
    p = Path(path) if path is not None else config_path()
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_name(p.name + ".tmp")
    try:
        tmp.write_text(
            json.dumps({"gravity": list(g)}, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, p)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise
    return p


def clear_config(path: str | Path | None = None) -> bool:
    """Delete the config file; returns whether it existed."""
    p = Path(path) if path is not None else config_path()
    try:
        p.unlink()
    except FileNotFoundError:
        return False
    return True


def format_gravity(g: Sequence[float]) -> str:
    return "({:g}, {:g}, {:g})".format(*g)
