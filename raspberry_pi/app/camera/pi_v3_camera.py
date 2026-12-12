from typing import Any, override

from app.camera.picamera2_camera import Picamera2Camera
from app.camera.size import Size


class PiV3Camera(Picamera2Camera):
    """Raspberry Pi Camera V3 "Wide".

    Calls itself "imx708_wide".
    """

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
            sensor_width=2304,
            sensor_height=1296,
            width=1152,
            height=648,
        )
