# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0903,W2301
from collections.abc import Buffer
from datetime import datetime
from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike

from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder


class Yuv420Decoder(Decoder):
    """Adapts buffers encoded as YUV420."""

    def __init__(self, size: Size):
        print(f"[{datetime.now()}] " + "*** Decoder: Yuv420Decoder")
        self._size = size
        self._y_len = size.width * size.height

    @override
    def mono(self, buffer: Buffer) -> MatLike:
        # truncate, ignore chrominance. this makes a view, very fast (300 ns)
        img = np.frombuffer(buffer, dtype=np.uint8, count=self._y_len)
        # this makes a view, very fast (150 ns)
        return img.reshape((self._size.height, self._size.width))  # type: ignore

    @override
    def color(self, buffer: Buffer) -> MatLike:
        img = np.frombuffer(buffer, dtype=np.uint8)
        img = img.reshape((self._size.height * 3 // 2, self._size.width))
        img_bgr = cv2.cvtColor(img, cv2.COLOR_YUV2BGR_I420)
        return np.ascontiguousarray(img_bgr)
