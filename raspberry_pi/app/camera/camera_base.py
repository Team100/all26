from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike

from app.camera.camera_protocol import Request
from app.decoder.decoder_protocol import Decoder
from app.projection.projection_protocol import Projection


class DecodeColorFirst(Exception):
    """Since we optionally transform color to mono, but can't
    do the reverse, you should pull the color frame first
    if you're going to want both."""


class RequestBase(Request):
    """Request base class implements buffer->mat conversion."""

    def __init__(
        self,
        fps: float,
        decoder: Decoder,
        projection: Projection,
    ):
        self._fps = fps
        self._decoder = decoder
        self._projection = projection
        # Initialized lazily.
        self._color: MatLike | None = None
        # Converted from color if it exists.
        self._mono: MatLike | None = None

    @override
    def fps(self) -> float:
        return self._fps

    @override
    def color(self) -> MatLike:
        if self._mono is not None:
            raise DecodeColorFirst()
        with self._buffer() as buffer:
            raw = self._decoder.color(buffer)
            self._color = self._projection.undistort(raw)
            return self._color

    @override
    def mono(self) -> MatLike:
        with self._buffer() as buffer:
            if self._color is not None:
                # Color frame exists, it's quick to convert.
                self._mono = cv2.cvtColor(self._color, cv2.COLOR_BGR2GRAY)
                self._mono = np.ascontiguousarray(self._mono)
            else:
                # No color frame available, decode to mono.
                raw = self._decoder.mono(buffer)
                self._mono = self._projection.undistort(raw)
            return self._mono
