import dataclasses

from wpimath.geometry import Transform3d
from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Blip:
    """AprilTag corner pixels (x,y) using normalized, undistorted coordinates.

    The normalized coordinates have unit focal length and zero center, i.e.

    x = (u-cx)/fx
    y = (v-cy)/fy

    The reason to use normalized, undistorted coordinates is so that the
    receiver doesn't need to know the sender's intrinsics.

    Covariances are also expressed in normalized terms.

    The pose is not to be relied on, it's just for debugging.
    """

    timestamp: wpistruct.int64
    """Server time of the entire frame, in microseconds."""
    id: wpistruct.int32
    """Apriltag id number."""

    x0: float
    """Lower-left x"""
    y0: float
    """Lower-left y."""
    c011: float
    """Lower-left covariance matrix 11"""
    c012: float
    """Lower-left covariance matrix 12"""
    c021: float
    """Lower-left covariance matrix 21"""
    c022: float
    """Lower-left covariance matrix 22"""

    x1: float
    """Lower-right x."""
    y1: float
    """Lower-right y."""
    c111: float
    """Lower-right covariance matrix 11"""
    c112: float
    """Lower-right covariance matrix 12"""
    c121: float
    """Lower-right covariance matrix 21"""
    c122: float
    """Lower-right covariance matrix 22"""

    x2: float
    """Upper-right x."""
    y2: float
    """Upper-right y."""
    c211: float
    """Upper-right covariance matrix 11"""
    c212: float
    """Upper-right covariance matrix 12"""
    c221: float
    """Upper-right covariance matrix 21"""
    c222: float
    """Upper-right covariance matrix 22"""

    x3: float
    """Upper-left x."""
    y3: float
    """Upper-left y."""
    c311: float
    """Upper-left covariance matrix 11"""
    c312: float
    """Upper-left covariance matrix 12"""
    c321: float
    """Upper-left covariance matrix 21"""
    c322: float
    """Upper-left covariance matrix 22"""

    pose: Transform3d
    """Camera-relative pose, for debugging, using unit tag size and unit focal length."""
