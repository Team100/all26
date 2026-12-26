from typing import override

from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera
from app.decoder.decoder_protocol import Decoder
from app.decoder.mjpeg_decoder import MjpegDecoder


class ArducamOv9782Camera(V4L2Camera):
    """Arducam OV9782 board camera.

    Calls itself "Arducam OV9782 USB Camera: Ardu".
    """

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

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=1280,
            sensor_height=800,
            width=1280,
            height=800,
        )

    @override
    def _decoder(self) -> Decoder:
        return MjpegDecoder(self.get_size())

    @override
    def _ns_per_row(self) -> int:
        # spec is 120 fps, 800 rows
        return 10416
