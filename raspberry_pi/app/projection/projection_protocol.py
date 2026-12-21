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

    # def normalize(
    #     self, p: tuple[float, float]
    # ) -> tuple[tuple[float, float], NDArray[np.float32]]:
    #     """Normalize a point from the undistorted frame.

    #     Returns the normalized coordinates:

    #         x = (u-cx)/fx
    #         y = (v-cy)/fy

    #     And the normalized covariance matrix for the point.

    #     For our cameras most values end up between -1 and 1.

    #     The covariances end up looking quite small since the focal length
    #     is usually measured in many hundreds."""
    #     ...

    def ns_per_row(self) -> int:
        """For calculating fix timing with rolling-shutter camera, in
        nanoseconds per row.
        For 1080 rows at 30 fps (e.g. the GMSL camera), this is 30864.
        For a global-shutter camera, this is zero.
        """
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

        TODO: measure delay

        servertime: upper left corner microseconds from Sync.
        p:          pixels from the undistorted frame"""
        ...

    def distort(self, p: tuple[float, float]) -> tuple[float, float]:
        """Project the given points from undistorted frame into the
        original distorted frame.  This is mostly useful to extract
        the original frame timing.

        p: a NORMALIZED pixel in the UNDISTORTED frame
        return: an UNNORMALIZED pixel in the DISTORTED frame
        """
        ...

    def unproject(self, p: tuple[float, float]) -> tuple[float, float, float]:
        """Project the given point from the distorted frame into a 3d vector
        of arbitrary length.

        This is VERY SLOW, really only useful for tests.

        p: the raw (u, v) pixel of the DISTORTED raw sensor frame
        return: a 3d vector.  Probably you want x/z and y/z."""
        ...

    def row_delay_us(self, p: tuple[float, float]) -> int:
        """Compute delay due to rolling shutter.
        
        Redistort the given point to find the row in the sensor.        
        
        p: pixel from the undistorted frame"""
        ...

class ProjectionFactory(Protocol):
    """Allow the camera to instantiate the projector since its resolution needs
    to match the camera sensor resolution and timing.

    ns_per_row: for rolling-shutter cameras, e.g. 1080 at 30 fps is 30864, global-shutter is zero.
    width: sensor pixels
    height: sensor pixels"""

    def get(
        self,
        ns_per_row: int,
        width: int,
        height: int,
    ) -> Projection: ...
