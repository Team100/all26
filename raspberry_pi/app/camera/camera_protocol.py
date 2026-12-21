from typing import Protocol

from cv2.typing import MatLike

from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder
from app.projection.projection_protocol import Projection


class Request(Protocol):
    """A single camera frame."""

    def fps(self) -> float:
        """FPS calculated from the previous capture."""
        ...

    def timestamp_boottime_us(self) -> int:
        """Timestamp of the capture instant, relative to "boot time", in microseconds."""
        ...

    def release(self) -> None:
        """Release the buffer back to the pool."""
        ...

    def color(self) -> MatLike:
        """Color, 3 bytes per pixel, BGR OpenCV CV_8UC3, undistorted."""
        ...

    def mono(self) -> MatLike:
        """Monochrome, one byte per pixel, OpenCV CV_8UC1, undistorted."""
        ...


class Camera(Protocol):
    """Interface spec for camera types."""

    def num(self) -> int: ...
    def capture_request(self) -> Request: ...
    def stop(self) -> None: ...
    def get_size(self) -> Size: ...
    def get_projection(self) -> Projection: ...

    # these are private aspects of configuration.
    def _extra_delay_ms(self) -> float:
        """Delay found using the camera delay tester, in milliseconds."""
        ...

    def _ae_enable(self) -> bool:
        """Enable Automatic Exposure.
        Must be true for outside or in bright sun."""
        ...

    def _analogue_gain(self) -> float:
        """Analog gain, range varies by camera, >= 1.0
        To minimize blur, set this as high as possible."""
        ...

    def _exposure_time(self) -> int:
        """Exposure time in microseconds.
        Value varies by sensor.  Typically 500 to 2000"""
        ...

    def _format(self) -> str:
        """Format, e.g. MJPEG YUYV, UYVY, etc"""
        ...

    def _decoder(self) -> Decoder: ...

    def _ns_per_row(self) -> int:
        """For rolling-shutter camera.
        1080 at 30 fps is 30864.
        global-shutter camera is zero (all rows together)."""
        ...
