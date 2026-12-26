# pylint: disable=C0103,C0114,E0401,E1101,R0801,R0903,R0914,R0915
# pyright: ignore[reportUndefinedVariable]

import math
from datetime import datetime
from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike, Moments
from numpy.typing import NDArray

from app.analysis.analysis_protocol import ColorAnalysis
from app.dashboard.display_util import DisplayUtil
from app.network.network_protocol import Network
from app.network.target import Target
from app.network.unit3d import Unit3d
from app.projection.projection_protocol import Projection

# GREEN TARGET VALUES
# object_lower = np.array((40, 50, 100))
# object_higher = np.array((70, 255, 255))
# get these values from changing the range till the object is highlighted

# WHITE TARGET VALUES
# object_lower: NDArray[np.int32] = np.array((0, 0, 200))
# object_higher: NDArray[np.int32] = np.array((255, 150, 255))

# YELLOW TARGET VALUES (outside)
#  object_lower: NDArray[np.int32] = np.array((15, 100, 133))
# object_higher: NDArray[np.int32] = np.array((35, 255, 255))

# YELLOW TARGET VALUES (inside)
# object_lower: NDArray[np.int32] = np.array((15, 45, 45))
# object_higher: NDArray[np.int32] = np.array((35, 265, 260))

# https://medium.com/@pkusolruangchai/find-hsv-range-interactive-sliders-in-opencv-1571c4c64433

DEBUG = False


class Blobs(ColorAnalysis):
    """A wrapper for OpenCV target finding."""

    def __init__(
        self,
        proj: Projection,
        network: Network,
        object_lower: NDArray[np.int32],
        object_higher: NDArray[np.int32],
    ) -> None:
        """
        Finds blobs within a color range in HSV.

        Note: hue values are 0-180, half the usual range.

        :cam: camera implementation
        :network: to send results
        :object_lower: ([H, S, V]) lower bound
        :object_higher: ([H, S, V]) upper bound
        """
        print(f"[{datetime.now()}] " + "*** ColorAnalysis: Blobs")
        self._proj = proj
        self._object_lower = object_lower
        self._object_higher = object_higher
        self._target_sender = network.get_target_sender()

    def contour_ok(self, moments: Moments, perimeter: float) -> bool:
        """Check contour size and shape."""
        area = moments["m00"]

        # Ignore too-small contours
        if area < 100:
            return False

        # Ignore too-large contours
        if area > 300000:
            return False

        # In a circle, A = C^2/4pi
        circle_area = perimeter * perimeter / (4 * math.pi)

        # Ignore non-round contours
        if area < 0.52 * circle_area:  # noqa: SIM103
            return False

        return True

    @override
    def analyze_color(
        self,
        img: MatLike,
        img_display: MatLike,
        servertime: int,
    ) -> None:
        """Find things in img_bgr

        :img: 24-bit color, distorted, for detection
        :img_display: distorted, for display, annotated.
        :servertime: drift-corrected server-time microsecond timestamp"""

        img_hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        img_hsv = np.ascontiguousarray(img_hsv)

        # Threshold for object color
        img_range = cv2.inRange(img_hsv, self._object_lower, self._object_higher)

        # sometimes it's useful to see the thresholded image
        # self.display.put(img_range)

        # Clean up the mask
        floodfill = img_range.copy()
        h, w = img.shape[:2]
        if DEBUG:
            print(f"h {h} w {w}")

        mask = np.zeros((h + 2, w + 2), np.uint8)
        cv2.floodFill(floodfill, mask, [0, 0], [255])
        # floodfill_inv = cv2.bitwise_not(floodfill)
        # img_floodfill = cv2.bitwise_or(img_range, floodfill_inv)
        median = cv2.medianBlur(img_range, 5)

        # Find contours
        contours, _ = cv2.findContours(median, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        K = self._proj.K()
        fx = K[0, 0]
        fy = K[1, 1]
        f = max(fx, fy)
        cx = K[0, 2]
        cy = K[1, 2]
        if DEBUG:
            print(f"fx {fx} fy {fy} cx {cx} cy {cy}")

        targets: list[Target] = []
        for contour in contours:
            moments: Moments = cv2.moments(contour)
            perimeter = cv2.arcLength(contour, True)

            if not self.contour_ok(moments, perimeter):
                continue

            area = moments["m00"]


            # Center point
            x_moment = moments["m10"]
            y_moment = moments["m01"]
            cX: int = int(x_moment / area)
            cY: int = int(y_moment / area)

            if DEBUG:
                print(f"cX {cX} cY {cY}")

            # ignore very close (low in frame) targets
            if cY > 600:
                continue

            xprime: float = (cX - cx) / fx
            yprime: float = (cY - cy) / fy

            row_timestamp_us: int = servertime + self._proj.row_delay_us(
                (xprime, yprime)
            )

            if DEBUG:
                print(f"xprime {xprime} yprime {yprime}")

            bearing = Unit3d(xprime, yprime, 1)
            
            length = math.sqrt(area)
            # apparent size of the target; roughly the angle subtended
            size = length / f 
            
            targets.append(Target(row_timestamp_us, bearing, size))

            DisplayUtil.contour(img_display, contour, cX, cY)

        # only send if there's anything to say
        if targets:
            self._target_sender.send(targets)
