import cv2
from cv2.typing import MatLike

from app.apriltag.tag_detection_protocol import TagDetection

FONT = cv2.FONT_HERSHEY_PLAIN
SCALE = 3
THICKNESS = 1
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)


def pt(x: tuple[float, float]) -> tuple[int, int]:
    return (int(x[0]), int(x[1]))


class DisplayUtil:
    """Methods for manipulating images for display."""

    @staticmethod
    def contour(image: MatLike, contour: MatLike, c_x: int, c_y: int) -> None:  # type: ignore
        """Draw the contour with a circle at the center (c_x, c_y)."""
        cv2.drawContours(image, [contour], -1, (0, 255, 0), 3)
        cv2.circle(image, (c_x, c_y), 7, (255, 0, 0), -1)

    @staticmethod
    def text(image: MatLike, msg: str, loc: tuple[int, int], row: int) -> None:
        """Write text message in the image.

        Note opencv 5 fonts look very different (!)

        :image: to write in
        :msg: text to write
        :loc: pixel location to start, upper left corner
        :row: for multiline messages, which row"""
        x, y = loc
        (size_w, size_h), baseline = cv2.getTextSize(msg, FONT, SCALE, THICKNESS)
        y = y + size_h + row * (size_h + baseline)
        cv2.rectangle(image, (x, y + baseline), (x + size_w, y - size_h), BLACK, -1)
        cv2.putText(image, msg, (x, y), FONT, SCALE, WHITE, THICKNESS)

    @staticmethod
    def tag(image: MatLike, tag: TagDetection) -> None: # type: ignore
        """Draws the tag outline and diagonals."""
        cv2.line(image, pt(tag.corner(0)), pt(tag.corner(1)), WHITE, 3)
        cv2.line(image, pt(tag.corner(1)), pt(tag.corner(2)), WHITE, 3)
        cv2.line(image, pt(tag.corner(2)), pt(tag.corner(3)), WHITE, 3)
        cv2.line(image, pt(tag.corner(3)), pt(tag.corner(0)), WHITE, 3)
        cv2.line(image, pt(tag.corner(0)), pt(tag.corner(2)), WHITE, 3)
        cv2.line(image, pt(tag.corner(1)), pt(tag.corner(3)), WHITE, 3)

    @staticmethod
    def rectangle(
        image: MatLike,
        center: tuple[int, int],
        extent: tuple[int, int],
        color: tuple[int, int, int],
    ) -> None:
        """Draws a rectangle around loc of size size"""
        x, y = center
        w, h = extent
        upper_left = (x - w // 2, y - h // 2)
        lower_right = (x + w // 2, y + h // 2)
        cv2.rectangle(image, upper_left, lower_right, color, 3)
