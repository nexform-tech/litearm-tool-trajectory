"""Trajectory recording and playback for LiteArm robots."""

from .mounting import (
    MOUNT_PRESETS,
    MountingError,
    gravity_for_mount,
    parse_gravity,
)
from .playback import PlaybackError, PlaybackStats, play
from .recording import RecordingError, record
from .trajectory import (
    MAX_GRASP_FORCE_N,
    MAX_GRIPPER_EVENTS,
    GripperEvent,
    Sample,
    Trajectory,
    TrajectoryFormatError,
    validate_events,
)

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "Sample",
    "Trajectory",
    "TrajectoryFormatError",
    "GripperEvent",
    "MAX_GRASP_FORCE_N",
    "MAX_GRIPPER_EVENTS",
    "validate_events",
    "RecordingError",
    "record",
    "PlaybackError",
    "PlaybackStats",
    "play",
    "MOUNT_PRESETS",
    "MountingError",
    "gravity_for_mount",
    "parse_gravity",
]
