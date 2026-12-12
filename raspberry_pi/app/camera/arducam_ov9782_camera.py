
from typing import override

from app.camera.v4l2_camera import V4L2Camera


class ArducamOv9782Camera(V4L2Camera):
    """Arducam OV9782 board camera."""
    @override
    def _extra_delay_ms(self) -> float:
        return 2.5

    @override
    def _ae_enable(self) -> bool:
        return False

    @override
    def _analogue_gain(self) -> float:
        return 1.0

    @override
    def _exposure_time(self) -> int:
        return 1000

    @override
    def _format(self) -> str:
        return "MJPEG"