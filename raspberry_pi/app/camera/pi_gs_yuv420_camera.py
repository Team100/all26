from typing import Any, override

from app.camera.picamera2_camera import Picamera2Camera


class PiGsYuv420Camera(Picamera2Camera):
    """Raspberry Pi Global Shutter Camera with YUV420 encoding.
    
    Because the YUV420 encoding includes a contiguous monochrome
    frame, it is quick to decode in mono, but it is slower than
    MJPEG for color."""

    @override
    def _extra_delay_ms(self) -> float:
        return 2.5

    @override
    def sensor(self) -> dict[str, Any]:
        return {
            "output_size": (self._size.sensor_width, self._size.sensor_height),
            "bit_depth": 10,
        }

    @override
    def _ae_enable(self) -> bool:
        return False

    @override
    def _analogue_gain(self) -> float:
        return 8.0

    @override
    def _exposure_time(self) -> int:
        return 2000

    @override
    def _format(self) -> str:
        return "YUV420"