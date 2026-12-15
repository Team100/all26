# pylint: disable=C0114,C0115,C0116,E0401,R0903,W2301
from collections.abc import Buffer
from typing import Protocol

from cv2.typing import MatLike


class Decoder(Protocol):
    def mono(self, buffer: Buffer) -> MatLike:
        """Monochrome, one byte per pixel, OpenCV CV_8UC1."""
        ...

    def color(self, buffer: Buffer) -> MatLike:
        """Color, 3 bytes per pixel, BGR OpenCV CV_8UC3."""
        ...
