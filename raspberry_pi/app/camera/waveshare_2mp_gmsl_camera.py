from typing import override

from app.camera.gmsl_camera import GMSLCamera
from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder
from app.decoder.uyvy_decoder import UyvyDecoder


class Waveshare2MpGmslCamera(GMSLCamera):
    """Waveshare 2MP GMSL Camera A, 118 degrees.
    There is one resolution available 1920x1080.
    The encoding is always UYVY.
    """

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

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=1920,
            sensor_height=1080,
            width=1920,
            height=1080,
        )

    @override
    def _decoder(self) -> Decoder:
        return UyvyDecoder(self.get_size())

    @override
    def _ns_per_row(self) -> int:
        # spec is 30 fps, 1080 rows
        return 30864
