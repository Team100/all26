from typing import override

from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera
from app.decoder.decoder_protocol import Decoder
from app.decoder.mjpeg_decoder import MjpegDecoder


class ThriftyCamera(V4L2Camera):
    """Thriftybot Thrifty Cam.

    Calls itself "SPCA2630 PC Camera: PC Camera".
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
        return "MJPEG"

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=1600,
            sensor_height=1304,
            width=1600,
            height=1304,
        )

    @override
    def _decoder(self) -> Decoder:
        return MjpegDecoder(self.get_size())

    @override
    def _ns_per_row(self) -> int:
        # 60 fps, 1304 rows
        return 12781