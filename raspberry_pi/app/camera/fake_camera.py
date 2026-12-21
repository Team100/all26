# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0801,R0903,R1732
from collections.abc import Buffer
from contextlib import AbstractContextManager, nullcontext
from datetime import datetime
from typing import override

import cv2
from cv2.typing import MatLike

from app.camera.camera_base import RequestBase
from app.camera.camera_protocol import Camera
from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder
from app.decoder.mat_decoder import MatDecoder
from app.projection.projection_protocol import Projection, ProjectionFactory
from app.util.timer import Timer


class FakeRequest(RequestBase):
    def __init__(
        self, img: MatLike, fps: float, decoder: Decoder, projection: Projection
    ) -> None:
        """
        img: must be 3-channel cv2 BGR.
        """
        super().__init__(fps, decoder, projection)
        self.img = img

    @override
    def timestamp_boottime_us(self) -> int:
        return (Timer.time_ns() // 1000) - 500

    @override
    def _buffer(self) -> AbstractContextManager[Buffer]:
        return nullcontext(self.img.copy().data)

    @override
    def release(self) -> None:
        pass


class FakeCamera(Camera):
    """A camera for desktop testing.

    Uses cv2.imread(), which can only read from the filesystem
    """

    def __init__(
        self,
        img: MatLike,
        projection_factory: ProjectionFactory,
    ) -> None:
        print(f"[{datetime.now()}] " + "*** Camera: FakeCamera")
       
        self._img: MatLike = img
       
        actualsize = self._img.shape[1::-1]
        self.h: int = self._img.shape[0]
        self.w: int = self._img.shape[1]
        self.c: int = self._img.shape[2]
        self.frame_time = Timer.time_ns()

        self._mono: MatLike = cv2.cvtColor(self._img, cv2.COLOR_RGB2GRAY)

        self._projection = projection_factory.get(
            self._ns_per_row(),
            actualsize[0],
            actualsize[1],
        )

    def image(self) -> MatLike:
        """For testing."""
        return self._img

    @override
    def get_projection(self) -> Projection:
        return self._projection

    @override
    def num(self) -> int:
        return 0

    @override
    def capture_request(self) -> FakeRequest:
        capture_start: int = Timer.time_ns()
        total_time_ms = (capture_start - self.frame_time) / 1000000
        self.frame_time = capture_start
        fps = 1000 / total_time_ms
        return FakeRequest(self._img, fps, self._decoder(), self._projection)

    @override
    def stop(self) -> None:
        pass

    @override
    def get_size(self) -> Size:
        return Size(
            sensor_width=self.w,
            sensor_height=self.h,
            width=self.w,
            height=self.h,
        )

    @override
    def _extra_delay_ms(self) -> float:
        return 0.0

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
        return ""

    @override
    def _decoder(self) -> Decoder:
        return MatDecoder()

    @override
    def _ns_per_row(self) -> int:
        return 0
