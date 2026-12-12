from typing import override

from app.camera.gmsl_camera import GMSLCamera


class Waveshare2MpGmslCamera(GMSLCamera):
    """Waveshare 2MP GMSL Camera A, 118 degrees."""

    @override
    def _extra_delay_ms(self) -> float:
        return 2.0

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
        return "UYVY"