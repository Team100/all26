# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0903,W2301
from collections.abc import Buffer
from datetime import datetime
from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.camera.size import Size
from app.decoder.decoder_protocol import Decoder


class UyvyDecoder(Decoder):
    """Adapts buffers encoded as UYVY."""

    def __init__(self, size: Size):
        print(f"[{datetime.now()}] " + "*** Decoder: UyvyDecoder")
        self._size = size

    @override
    def mono(self, buffer: Buffer) -> MatLike | None:
        img: NDArray[np.uint8] = np.frombuffer(buffer, dtype=np.uint8)
        img = img.reshape((self._size.height, self._size.width * 2))  # type: ignore
        img = img[1::2]
        # the stride above is just a noncontiguous view, so:
        return np.ascontiguousarray(img)

    @override
    def color(self, buffer: Buffer) -> MatLike | None:
        img: NDArray[np.uint8] = np.frombuffer(buffer, dtype=np.uint8)
        img = img.reshape((self._size.height, self._size.width, 2))  # type: ignore
        img_bgr: MatLike = cv2.cvtColor(img, cv2.COLOR_YUV2BGR_UYVY)
        return np.ascontiguousarray(img_bgr)
