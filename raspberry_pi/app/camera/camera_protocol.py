# pylint: disable=C0114,C0115,C0116,E0401,R0903,W2301
from collections.abc import Buffer
from contextlib import AbstractContextManager
from typing import Protocol

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder


class Request(Protocol):
    """The request makes available both a context-managed zero-copy
    frame buffer, and a decoder that produces OpenCV-compatible frames.
    The decoder make a copy of the frame (e.g. to decode JPEG), but
    it might not (e.g. a color frame from RGB888, or a grayscale
    frame from YUV420), so don't use the decoder output outside
    the scope of the buffer."""

    def fps(self) -> float:
        """FPS calculated from the previous capture."""
        ...

    def timestamp_boottime_us(self) -> int:
        """Timestamp of the capture instant, relative to "boot time", in microseconds."""
        ...

    def buffer(self) -> AbstractContextManager[Buffer]:
        """Context-managed Buffer containing a single frame.
        The encoding of this frame depends on the configuration
        of the camera."""
        ...

    def release(self) -> None:
        """Release the buffer back to the pool."""
        ...

    def mono(self, buffer: Buffer) -> MatLike | None:
        """Monochrome, one byte per pixel, OpenCV CV_8UC1,
        or None if decoding fails."""
        ...

    def color(self, buffer: Buffer) -> MatLike | None:
        """Color, 3 bytes per pixel, BGR OpenCV CV_8UC3,
        or None if decoding fails."""
        ...

class Camera(Protocol):
    """Interface spec for camera types."""

    def num(self) -> int: ...
    def capture_request(self) -> Request: ...
    def stop(self) -> None: ...
    def get_size(self) -> Size: ...
    def get_intrinsic(self) -> NDArray[np.float32]: ...
    def get_dist(self) -> NDArray[np.float32]: ...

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

    def decoder(self) -> Decoder:
        ...