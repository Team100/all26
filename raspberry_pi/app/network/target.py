import dataclasses

from wpiutil import wpistruct

from app.network.unit3d import Unit3d


@wpistruct.make_wpistruct  # type:ignore
@dataclasses.dataclass
class Target:
    """Game piece target."""

    timestamp: wpistruct.int64
    """Server time in microseconds, including rolling-shutter correction,
    and synchronized using Sync."""

    bearing: Unit3d
    """Direction to the target, as a normalized translation.
    Camera-relative: Z-ahead, X-right, Y-down."""

    size: float
    """Apparent size of the target.
    
    Used to compute range, given the actual size.
    For simplicity, this is actually just size in pixels divided by focal length.
    For small angles, this is roughly the apparent angle in radians."""
