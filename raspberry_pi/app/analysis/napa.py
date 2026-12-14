# pylint: disable=E1101,R0903

from typing import override

from cv2.typing import MatLike
from napa_vision import NapaDetector
from napa_vision.types import FiducialDetector, FiducialImageObservation
from wpimath.geometry._geometry import Pose3d, Transform3d

from app.analysis.analysis_protocol import MonoAnalysis
from app.apriltag.napa_detections import NapaTagDetection
from app.dashboard.display_util import DisplayUtil
from app.network.blip import Blip
from app.network.network_protocol import Network

ZERO_POSE = Transform3d(Pose3d(), Pose3d())


class Napa(MonoAnalysis):
    """A wrapper for the Napa AprilTag detector."""

    def __init__(
        self,
        network: Network,
    ) -> None:
        """Finds Apriltags & their corners.

        :network: to send results
        """

        print("*** MonoAnalysis: Napa")
        self._blip_sender = network.get_blip_sender()
        self._detector: FiducialDetector = Napa._get_detector()  # type: ignore

    @override
    def analyze_mono(
        self,
        img: MatLike,
        img_display: MatLike | None,
        servertime: int,
    ) -> None:
        """Detect from img, show on img_display, send (raw) corners over the network.
        :img: 8-bit mono, distorted, for detection.
        :img_display: distorted, for display, annotated with tag corners
        :servertime: drift-corrected server-time microsecond image timestamp"""

        result: list[FiducialImageObservation] = self._detector.detect(img)

        blips: list[Blip] = []
        for tag in (NapaTagDetection(x) for x in result):
            # TODO: try nonzero
            if tag.hamming() > 0:
                continue

            # Extract raw (x,y) corners from the tag.
            corners = tag.corners()

            # Send dummy pose data
            blips.append(
                Blip(
                    int(servertime),
                    tag.id(),
                    corners[0],
                    corners[1],
                    0,
                    0,
                    0,
                    0,
                    corners[2],
                    corners[3],
                    0,
                    0,
                    0,
                    0,
                    corners[4],
                    corners[5],
                    0,
                    0,
                    0,
                    0,
                    corners[6],
                    corners[7],
                    0,
                    0,
                    0,
                    0,
                    ZERO_POSE,
                )
            )
            if img_display is not None:
                DisplayUtil.tag(img_display, tag, ZERO_POSE)

        self._blip_sender.send(blips)

    @staticmethod
    def _get_detector() -> FiducialDetector:  # type: ignore

        config: dict[str, str | None | bool | int | float] = {
            "family": "tag36h11",  # default is 'tag36h11'. only one family supported at a time; for multiple at once, make another detector
            "min_tag_px": 16,  # default is 32. lowering this allows detection of more distant tags, but uses more performance (cost grows 1/x^2)
            "max_hamming": None,  # default is None
            "min_contrast": 10,  # default is 20. blur tends to produce low contrast, so a lower value is good for blur
            "min_border_cells": 21,  # default is 22
            "sharpening": 0.25,  # default is 0.25. ranges 0 to 1
            "max_detections": 128,  # default is 64. for calibration we use 100.
            "split_touching": False,  # bool or 'auto'
            "recover_shadows": False,  # turn this off for higher speed
            "shadow_min_tag_px": None,  # only affects the resampling for the above configuration, since we disable it, we can pass None here
            "soft_decode": False,
            "camera_gamma": None,
            "tag_shape": None,  # 'tall', 'wide', or None; halves sampling rates of tags on the specified axis
            "regrow_small_tags": False,  # experimental, tag36h11 only
            "threads": 1,  # TODO: perhaps test to see if using 2 is any better and still viable when running 2 cameras?
        }

        return NapaDetector(**config)
