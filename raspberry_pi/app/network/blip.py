import dataclasses

from wpiutil import wpistruct

from app.network.fix import Fix


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Blip:
    """Fixes corresponding to AprilTag corner pixels."""

    id: wpistruct.int32
    """Apriltag id number."""
    fix0: Fix
    """Lower-left"""
    fix1: Fix
    """Lower-left"""
    fix2: Fix
    """Upper-right"""
    fix3: Fix
    """Upper-left"""
