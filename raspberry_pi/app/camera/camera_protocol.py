# pylint: disable=C0114,C0115,C0116,E0401,R0903,W2301
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from app.camera.request_protocol import Request
from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder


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