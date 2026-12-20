from typing import Protocol

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.network.fix import Fix


class Projection(Protocol):
    """Interface spec for camera projection models."""

    def undistort(self, img: MatLike) -> MatLike:
        """Apply the reverse distortion map to the image."""
        ...

    def K(self) -> MatLike:
        """The intrinsic matrix for the __undistorted__ image.
        This should have the same focal length as the original,
        but the center will be different."""
        ...

    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        """The covariance of each pixel, measured in pixels

        :cov: covariance of pixels in the original distorted frame, (2, 2)
        :pairs: multiple pixel locations in the undistorted frame, (N, 1, 2)
        :return: multiple covariance arrays, (N, 2, 2)

        The "true" covariance of the sensor is usually assumed to be
        a constant across the sensor, e.g.

        [[1, 0],
         [0, 1]]

        The undistortion transform changes the relative scale of each pixel,
        so the uncertainty is no longer constant. This local scaling is exactly
        described by the Jacobian of the transform."""
        ...

    def normalize(
        self, p: tuple[float, float]
    ) -> tuple[tuple[float, float], NDArray[np.float32]]:
        """Normalize a point from the undistorted frame.

        Returns the normalized coordinates:

            x = (u-cx)/fx
            y = (v-cy)/fy

        And the normalized covariance matrix for the point.

        For our cameras most values end up between -1 and 1.

        The covariances end up looking quite small since the focal length
        is usually measured in many hundreds."""
        ...

    def fix(self, servertime: int, p: tuple[float, float]) -> Fix:
        """Return a normalized Fix corresponding to the supplied point.

        A Fix contains the normalized coordinates:

            x = (u-cx)/fx
            y = (v-cy)/fy

        And the normalized covariance matrix for the point.

        For our cameras most values end up between -1 and 1.

        The covariances end up looking quite small since the focal length
        is usually measured in many hundreds.

        :servertime:  microseconds from Sync
        :p:           pixels from the undistorted frame"""
        ...


class ProjectionFactory(Protocol):
    """Allow the camera to instantiate the projector since its resolution needs
    to match the camera sensor resolution."""

    def get(
        self,
        width: int,
        height: int,
    ) -> Projection: ...
