from typing import override

import numpy as np
from numpy.typing import NDArray

from app.network.fix import Fix
from app.projection.projection_protocol import Projection

SENSOR_NOISE = np.array([[1, 0], [0, 1]])
"""Actual noise in the sensor, this is the "distorted" view which gets
"stretched" below to make the covariance matrix.
TODO: make this adjustable"""


class ProjectionBase(Projection):
    @override
    def normalize(
        self, p: tuple[float, float]
    ) -> tuple[tuple[float, float], NDArray[np.float32]]:
        K = self.K()
        fx: float = K[0, 0]
        fy: float = K[1, 1]
        cx: float = K[0, 2]
        cy: float = K[1, 2]
        u: float = p[0]
        v: float = p[1]
        # we take the zeroth response here because cov() takes N pairs and
        # returns N matrixes (N, 2, 2)
        covprime = self.cov(SENSOR_NOISE, np.array([[[u, v]]]))[0]
        # normalize covariance using focal length
        # covariance is pixels squared, so divide by
        # focal length squared.
        f = np.array([[1 / fx, 0], [0, 1 / fy]], dtype=float)
        covprime = f @ covprime @ f.transpose()
        x: float = (u - cx) / fx
        y: float = (v - cy) / fy
        return ((x, y), *covprime.ravel())

    @override
    def fix(self, servertime: int, p: tuple[float, float]) -> Fix:
        K = self.K()
        fx: float = K[0, 0]
        fy: float = K[1, 1]
        cx: float = K[0, 2]
        cy: float = K[1, 2]
        u: float = p[0]
        v: float = p[1]
        covprime = self.cov(SENSOR_NOISE, np.array([[[u, v]]]))[0]
        # normalize covariance using focal length
        # covariance is pixels squared, so divide by
        # focal length squared.
        f = np.array([[1 / fx, 0], [0, 1 / fy]], dtype=float)
        covprime = f @ covprime @ f.transpose()
        x: float = (u - cx) / fx
        y: float = (v - cy) / fy
        return Fix(servertime, x, y, *covprime.ravel())
