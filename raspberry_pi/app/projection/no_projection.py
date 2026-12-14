from datetime import datetime
from typing import override

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection, ProjectionFactory


class NoProjection(Projection):
    """No distortion"""

    def __init__(self) -> None:
        print(f"[{datetime.now()}] *** Projection: NoProjection")

    @override
    def undistort(self, img: MatLike) -> MatLike:
        return img

    @override
    def K(self) -> MatLike:
        return np.array(
            [
                [1, 0, 0.5],
                [0, 1, 0.5],
                [0, 0, 1],
            ]
        )

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        return np.array([[1, 0], [0, 1]])


class NoProjectionFactory(ProjectionFactory):
    def get(self, width: int, height: int) -> NoProjection:
        return NoProjection()
