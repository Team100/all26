import dataclasses

from wpiutil import wpistruct

from app.network.unit3d import Unit3d


@wpistruct.make_wpistruct  # type:ignore
@dataclasses.dataclass
class Target:
    """Game piece target."""

    timestamp: wpistruct.int64
    """Server time in microseconds."""

    bearing: Unit3d
    """Direction to the target, as a normalized translation.
    Camera-relative: Z-ahead, X-right, Y-down."""

    range: float
    """Normalized distance to the target, using unit focal length."""
