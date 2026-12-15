import dataclasses
from typing import Self

import numpy as np
from numpy.typing import NDArray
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

    @classmethod
    def get(
        cls,
        timestamp: int,
        id: int,
        t0: tuple[tuple[float, float], NDArray[np.float32]],
        t1: tuple[tuple[float, float], NDArray[np.float32]],
        t2: tuple[tuple[float, float], NDArray[np.float32]],
        t3: tuple[tuple[float, float], NDArray[np.float32]],
    ) -> Self:
        """Blip for four normalized corners with covariances.

        See Projection.normalize()."""
        (p0, c0) = t0
        (p1, c1) = t1
        (p2, c2) = t2
        (p3, c3) = t3
        return cls(
            timestamp,
            id,
            p0[0],
            p0[1],
            c0[0, 0],
            c0[0, 1],
            c0[1, 0],
            c0[1, 1],
            p1[0],
            p1[1],
            c1[0, 0],
            c1[0, 1],
            c1[1, 0],
            c1[1, 1],
            p2[0],
            p2[1],
            c2[0, 0],
            c2[0, 1],
            c2[1, 0],
            c2[1, 1],
            p3[0],
            p3[1],
            c3[0, 0],
            c3[0, 1],
            c3[1, 0],
            c3[1, 1],
        )
