"""Trajectory recording and playback for LiteArm robots."""

from .playback import PlaybackError, PlaybackStats, play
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
    "PlaybackStats",
    "play",
]
