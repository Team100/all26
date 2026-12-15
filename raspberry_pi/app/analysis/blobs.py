# pylint: disable=C0103,C0114,E0401,E1101,R0801,R0903,R0914,R0915
# pyright: ignore[reportUndefinedVariable]

import math
from datetime import datetime
from typing import override

import cv2
import numpy as np
from cv2.typing import MatLike, Moments
from numpy.typing import NDArray
from wpimath.geometry import Translation3d

from app.analysis.analysis_protocol import ColorAnalysis
from app.camera.camera_protocol import Camera
from app.dashboard.display_util import DisplayUtil
from app.network.network_protocol import Network
from app.network.target import Target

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
        cam: Camera,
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
        self._proj = cam.get_projection()
        self._object_lower = object_lower
        self._object_higher = object_higher
        self._target_sender = network.get_target_sender()

    @override
    def analyze_color(
        self,
        img: MatLike,
        img_display: MatLike | None,
        servertime: int,
        min_pixels: int,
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
        targets: list[Target] = []

        K = self._proj.K()
        fx = K[0, 0]
        fy = K[1, 1]
        cx = K[0, 2]
        cy = K[1, 2]
        if DEBUG:
            print(f"fx {fx} fy {fy} cx {cx} cy {cy}")

        for contour in contours:
            # https://en.wikipedia.org/wiki/Image_moment
            mmnts: Moments = cv2.moments(contour)

            # reject too small (m00 is in pixels)
            if mmnts["m00"] < min_pixels:
                continue

            # reject if not round enough

            # Roundness tolerance

            roundtolo = 0.52

            perimeter = cv2.arcLength(contour, True) ** 2

            area = cv2.contourArea(contour)

            # In a circle, the area is c^2 over 4 pi
            fourpi = 4 * 3.14

            if area < roundtolo * (perimeter / fourpi):
                continue
            k_area = 1.50e4

            cX: int = int(mmnts["m10"] / mmnts["m00"])
            cY: int = int(mmnts["m01"] / mmnts["m00"])

            if DEBUG:
                print(f"cX {cX} cY {cY}")

            # Insures that range_1 always has a value
            range_1: float = 0

            # Avoid divide by zero with this check
            if area >= min_pixels:
                range_1 = math.sqrt(k_area / area)

            low_y = 600

            if low_y < cY:
                continue

            min_area = 100
            max_area = 300000
            if mmnts["m00"] < min_area or mmnts["m00"] > max_area:
                continue

            xprime: float = (cX - cx) / fx
            yprime: float = (cY - cy) / fy

            if DEBUG:
                print(f"xprime {xprime} yprime {yprime}")

            final = np.array([xprime, yprime, 1], dtype=np.float64)
            norm = np.linalg.norm(final)
            if norm < 1e-9:
                final = np.array([0, 0, 0])
            else:
                final = final / norm
            bearing = Translation3d(final)
            targets.append(Target(int(servertime), bearing, range_1))

            if img_display is not None:
                DisplayUtil.contour(img_display, contour, cX, cY)

            # only send if there's anything to say
            self._target_sender.send(targets)
