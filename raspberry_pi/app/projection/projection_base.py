from typing import override

import numpy as np

from app.network.fix import Fix
from app.projection.projection_protocol import Projection

SENSOR_NOISE = np.array([[1, 0], [0, 1]])
"""Actual noise in the sensor, this is the "distorted" view which gets
"stretched" below to make the covariance matrix.
TODO: make this adjustable"""


class ProjectionBase(Projection):
    # @override
    # def normalize(
    #     self, p: tuple[float, float]
    # ) -> tuple[tuple[float, float], NDArray[np.float32]]:
    #     K = self.K()
    #     fx: float = K[0, 0]
    #     fy: float = K[1, 1]
    #     cx: float = K[0, 2]
    #     cy: float = K[1, 2]
    #     u: float = p[0]
    #     v: float = p[1]
    #     covprime = self.cov(SENSOR_NOISE, np.array([[[u, v]]]))[0]
    #     f = np.array([[1 / fx, 0], [0, 1 / fy]], dtype=float)
    #     covprime = f @ covprime @ f.transpose()
    #     x: float = (u - cx) / fx
    #     y: float = (v - cy) / fy
    #     return ((x, y), *covprime.ravel())

    @override
    def fix(self, servertime: int, p: tuple[float, float]) -> Fix:
        K = self.K()
        fx: float = K[0, 0]
        fy: float = K[1, 1]
        cx: float = K[0, 2]
        cy: float = K[1, 2]
        u: float = p[0]
        v: float = p[1]

        # Compute the servertime for this point.
        # Servertime is the upper-left corner, so add a delay
        # per row.

        # note v is from the *undistorted* frame, so we need to
        # redistort it to find the row in the sensor.

        _, row = self.distort(p)

        row_delta_ns: int = int(row * self.ns_per_row())
        row_timestamp_us: int = servertime + row_delta_ns // 1000

        # Normalize pixels using the intrinsics.

        x: float = (u - cx) / fx
        y: float = (v - cy) / fy

        # Take the zeroth item here because cov() takes N pairs and
        # returns N matrixes (N, 2, 2).

        covprime = self.cov(SENSOR_NOISE, np.array([[[u, v]]]))[0]

        # Normalize covariance using focal length change-of-basis.

        f = np.array([[1 / fx, 0], [0, 1 / fy]], dtype=float)
        covprime = f @ covprime @ f.transpose()

        return Fix(row_timestamp_us, x, y, *covprime.ravel())
