from typing import Protocol

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray


class Projection(Protocol):
    """Interface spec for camera projection models."""

    def undistort(self, img: MatLike) -> MatLike:
        """Apply the reverse distortion map to the image."""
        ...

    def K(self) -> MatLike:
        """The intrinsic matrix for the undistorted image.
        This should have the same focal length as the original,
        but the center will be different."""
        ...

    # def undistortPoints(self, pairs: MatLike) -> MatLike:
    #     """Apply the reverse distortion map to the points."""
    #     ...

    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        """The covariance of each pixel.

        :cov: covariance of pixels in the original distorted frame
        :pairs: pixel locations in the undistorted frame

        The "true" covariance of the sensor is usually assumed to be
        a constant across the sensor, e.g.

        [[1, 0],
         [0, 1]]

        The undistortion transform changes the relative scale of each pixel,
        so the uncertainty is no longer constant. This local scaling is exactly
        described by the Jacobian of the transform."""
        ...


class ProjectionFactory(Protocol):
    """Allow the camera to instantiate the projector since its resolution needs
    to match the camera sensor resolution."""

    def get(
        self,
        width: int,
        height: int,
    ) -> Projection: ...
