from typing import Any, override

from app.camera.picamera2_camera import Picamera2Camera
from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder
from app.decoder.mjpeg_decoder import MjpegDecoder


class PiGsMjpegCamera(Picamera2Camera):
    """Raspberry Pi Global Shutter Camera with MJPEG encoding.

    Calls itself "imx296".

    The 24-bit compressed RGB encoding option from the camera
    is a good choice for color analysis.

    Remember that when OpenCV says "RGB" it really means "BGR"
    github.com/raspberrypi/picamera2/issues/848"""

    @override
    def _extra_delay_ms(self) -> float:
        return 2.5

    @override
    def sensor(self) -> dict[str, Any]:
        return {
            "output_size": (
                self.get_size().sensor_width,
                self.get_size().sensor_height,
            ),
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
        return "RGB888"

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=1456,
            sensor_height=1088,
            width=1408,
            height=1088,
        )

    @override
    def _decoder(self) -> Decoder:
        return MjpegDecoder(self.get_size())

    @override
    def _ns_per_row(self) -> int:
        # spec is 60 fps, 1088 rows
        return 15318