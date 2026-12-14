# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0902,R0903,R0913,R0917,W2301
import dataclasses

from wpimath.geometry import Rotation3d, Transform3d
from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Blip:
    """AprilTag pose"""

    timestamp: wpistruct.int64
    """server microseconds"""
    id: wpistruct.int32
    """tag id"""
    pose: Transform3d
    """camera-relative"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class BlipWithCorners:
    """AprilTag pose with corner pixels (x,y)"""

    timestamp: wpistruct.int64
    """Server time in microseconds."""
    id: wpistruct.int32
    """Apriltag id number."""
    # The corners are laid out as primitives because python can't do an array.
    # https://github.com/robotpy/mostrobotpy/issues/272
    x0: float
    """Lower-left x."""
    y0: float
    """Lower-left y."""
    x1: float
    """Lower-right x."""
    y1: float
    """Lower-right y."""
    x2: float
    """Upper-right x."""
    y2: float
    """Upper-right y."""
    x3: float
    """Upper-left x."""
    y3: float
    """Upper-left y."""
    pose: Transform3d
    """Camera-relative pose."""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class NormalizedBlipWithCorners:
    """AprilTag corner pixels (x,y) using normalized, undistorted coordinates.

    The normalized coordinates have unit focal length and zero center, i.e.

    x = (u-cx)/fx
    y = (v-cy)/fy

    The reason to use normalized, undistorted coordinates is so that the
    receiver doesn't need to know the sender's intrinsics.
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
    """Camera-relative pose, for debugging"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Target:
    # """Game piece target"""
    # area: int
    """target area"""

    timestamp: wpistruct.int64
    """server microseconds"""
    sight: Rotation3d
    """camera-relative; note this is now oriented so Z is the camera bore, not X"""
    range: float
    """the target's distance in meters"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncRequest:
    """Clock sync request packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncReply:
    """Clock sync reply packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""
    rec: wpistruct.int64
    """server microseconds"""
    xmt: wpistruct.int64
    """server microseconds"""
