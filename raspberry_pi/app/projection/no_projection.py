from datetime import datetime
from typing import override

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_base import ProjectionBase
from app.projection.projection_protocol import ProjectionFactory

DEBUG = False


class NoProjection(ProjectionBase):
    """No distortion"""

    def __init__(self, width: int, height: int) -> None:
        print(f"[{datetime.now()}] *** Projection: NoProjection")
        self.cx = width / 2
        self.cy = height / 2
        self.fx = height
        self.fy = height  # so that fx and fy are the same

    @override
    def undistort(self, img: MatLike) -> MatLike:
        return img

    @override
    def K(self) -> MatLike:
        return np.array(
            [
                [self.fx, 0, self.cx],
                [0, self.fy, self.cy],
                [0, 0, 1],
            ]
        )

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        N = pairs.shape[0]
        return np.broadcast_to(cov, (N, 2, 2))

    @override
    def ns_per_row(self) -> int:
        return 0

    @override
    def distort(self, p: tuple[float, float]) -> tuple[float, float]:
        return p

    @override
    def unproject(self, p: tuple[float, float]) -> tuple[float, float, float]:
        return (p[0], p[1], 1)


class NoProjectionFactory(ProjectionFactory):
    def get(self, ns_per_row: int, width: int, height: int) -> NoProjection:
        return NoProjection(width, height)
