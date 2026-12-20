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
    x: float
    y: float
    c11: float
    c12: float
    c21: float
    c22: float
