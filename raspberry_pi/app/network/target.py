import dataclasses

from wpimath.geometry import Translation3d
from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type:ignore
@dataclasses.dataclass
class Target:
    """Game piece target."""

    timestamp: wpistruct.int64
    """Server time in microseconds."""

    bearing: Translation3d
    """Direction to the target, as a normalized translation.
    Camera-relative: Z-ahead, X-right, Y-down."""

    range: float
    """Normalized distance to the target, using unit focal length."""
