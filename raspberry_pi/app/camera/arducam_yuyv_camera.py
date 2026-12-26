from typing import override

from app.camera.v4l2_camera import V4L2Camera


class ArducamYuYvCamera(V4L2Camera):
    """Arducam board camera using YUYV encoding.

    The YUYV encoding seems worse for all uses than the
    MJPEG encoding, because YUYV moves much more data,
    and because YUYV is an interleaved encoding, so it
    is not particuarly fast to decode."""

    @override
    def _extra_delay_ms(self) -> float:
        return 2.5

    @override
    def _ae_enable(self) -> bool:
        return False

    @override
    def _analogue_gain(self) -> float:
        return 2.0

    @override
    def _exposure_time(self) -> int:
        return 1000

    @override
    def _format(self) -> str:
        return "YUYV"