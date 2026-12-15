from typing import override

import numpy as np
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection


class ProjectionBase(Projection):

    @override
    def normalize(
        self, p: tuple[float, float]
    ) -> tuple[tuple[float, float], NDArray[np.float32]]:
        K = self.K()
        fx = K[0, 0]
        fy = K[1, 1]
        cx = K[0, 2]
        cy = K[1, 2]
        u = p[0]
        v = p[1]
        covprime = self.cov(np.array([[1, 0], [0, 1]]), np.array([[[u, v]]]))[0]
        # normalize covariance using focal length
        # covariance is pixels squared, so divide by
        # focal length squared.
        f = np.array([[1/fx, 0], [0, 1/fy]], dtype=float)
        covprime = f @ covprime @ f.transpose()
        return (((u - cx) / fx, (v - cy) / fy), covprime)
