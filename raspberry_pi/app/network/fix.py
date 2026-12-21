import dataclasses

from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type:ignore
@dataclasses.dataclass
class Fix:
    """A Fix is a measurement of a landmark in a camera frame, using
    normalized, undistorted coordinates.

    The normalized coordinates have unit focal length and zero center, i.e.

    x = (u-cx)/fx
    y = (v-cy)/fy

    The reason to use normalized, undistorted coordinates is so that the
    receiver doesn't need to know the sender's intrinsics.

    Covariances are also expressed in normalized terms.

    Because different rows in the camera are exposed at different times, each Fix
    has its own timestamp, synchronized with the server using the Sync protocol.

    Because the camera frame is "undistorted," the uncertainty of the measurement
    varies, and so the full covariance matrix is included in each Fix.
    """

    timestamp: wpistruct.int64
    """ Server time in microseconds, including rolling-shutter correction, and
    synchronized using Sync, so it is assumed to be exactly in sync with
    the real server time; there are no additional offsets.
    """
    x: float
    """Undistorted normalized x (horizontal, positive-right)"""
    y: float
    """Undistorted normalized y (vertical, positive-down)"""
    c11: float
    """Variance of x"""
    c12: float
    """Covariance between x and y"""
    c21: float
    """Covariance between x and y"""
    c22: float
    """Variance of y"""
