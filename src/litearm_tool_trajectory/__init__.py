"""Trajectory recording and playback for LiteArm robots."""

from .mounting import (
    MOUNT_PRESETS,
    MountingError,
    gravity_for_mount,
    parse_gravity,
)
from .playback import PlaybackError, PlaybackProgress, PlaybackStats, play
from .recording import RecordingError, record
from .trajectory import Sample, Trajectory, TrajectoryFormatError

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "Sample",
    "Trajectory",
    "TrajectoryFormatError",
    "RecordingError",
    "record",
    "PlaybackError",
    "PlaybackProgress",
    "PlaybackStats",
    "play",
    "MOUNT_PRESETS",
    "MountingError",
    "gravity_for_mount",
    "parse_gravity",
]
