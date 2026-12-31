"""Trajectory recording and playback for LiteArm robots."""

from .mounting import (
    MOUNT_PRESETS,
    MountingError,
    gravity_for_mount,
    parse_gravity,
)
from .playback import (
    DEFAULT_MAX_JOINT_SPEED,
    PlaybackError,
    PlaybackStats,
    max_playback_speed,
    play,
)
from .recording import RecordingError, record
from .trajectory import (
    MAX_GRASP_FORCE_N,
    MAX_GRIPPER_EVENTS,
    GripperEvent,
    GripperSample,
    Sample,
    Trajectory,
    TrajectoryFormatError,
    validate_events,
    validate_gripper_samples,
)

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "Sample",
    "Trajectory",
    "TrajectoryFormatError",
    "GripperEvent",
    "GripperSample",
    "MAX_GRASP_FORCE_N",
    "MAX_GRIPPER_EVENTS",
    "validate_events",
    "validate_gripper_samples",
    "RecordingError",
    "record",
    "PlaybackError",
    "PlaybackStats",
    "play",
    "DEFAULT_MAX_JOINT_SPEED",
    "max_playback_speed",
    "MOUNT_PRESETS",
    "MountingError",
    "gravity_for_mount",
    "parse_gravity",
]
