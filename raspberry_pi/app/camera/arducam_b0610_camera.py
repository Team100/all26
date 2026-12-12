from typing import override

from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera


class ArducamB0610Camera(V4L2Camera):
    """Arducam B0610 triple-board camera.

    Calls itself "Arducam Global Shutter 2.3MP".

    We've found this camera misidentifies as USB-2
    about 25% of the time, which makes it useless to us."""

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
        return 10000

    @override
    def _format(self) -> str:
        return "MJPEG"

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=1920,
            sensor_height=1200,
            width=1920,
            height=1200,
        )
