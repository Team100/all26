import dataclasses
from typing import Self

import numpy as np
from numpy.typing import NDArray
from wpiutil import wpistruct

from app.network.fix import Fix


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Blip:
    """Fixes corresponding to AprilTag corner pixels."""

    timestamp: wpistruct.int64
    """Server time of the entire frame, in microseconds."""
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

        TODO: timestamp per fix

        See Projection.normalize()."""
        (p0, c0) = t0
        (p1, c1) = t1
        (p2, c2) = t2
        (p3, c3) = t3
        return cls(
            timestamp,
            id,
            Fix(timestamp, p0[0], p0[1], c0[0, 0], c0[0, 1], c0[1, 0], c0[1, 1]),
            Fix(timestamp, p1[0], p1[1], c1[0, 0], c1[0, 1], c1[1, 0], c1[1, 1]),
            Fix(timestamp, p2[0], p2[1], c2[0, 0], c2[0, 1], c2[1, 0], c2[1, 1]),
            Fix(timestamp, p3[0], p3[1], c3[0, 0], c3[0, 1], c3[1, 0], c3[1, 1]),
        )
