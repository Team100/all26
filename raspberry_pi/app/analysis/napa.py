# pylint: disable=E1101,R0903

from typing import override

from cv2.typing import MatLike
from napa_vision import NapaDetector
from napa_vision.types import FiducialDetector, FiducialImageObservation

from app.analysis.analysis_protocol import MonoAnalysis
from app.apriltag.napa_detections import NapaTagDetection
from app.dashboard.display_util import DisplayUtil
from app.network.blip import Blip
from app.network.network_protocol import Network
from app.projection.projection_protocol import Projection


class Napa(MonoAnalysis):
    """A wrapper for the Napa AprilTag detector."""

    def __init__(
        self,
        proj: Projection,
        network: Network,
    ) -> None:
        """Finds Apriltags & their corners.

        :network: to send results
        """

        print("*** MonoAnalysis: Napa")
        self._proj = proj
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

            corners = tag.corners()

            f0 = self._proj.fix(servertime, corners[0:2])
            f1 = self._proj.fix(servertime, corners[2:4])
            f2 = self._proj.fix(servertime, corners[4:6])
            f3 = self._proj.fix(servertime, corners[6:8])

            blips.append(Blip(tag.id(), f0, f1, f2, f3))

            if img_display is not None:
                DisplayUtil.tag(img_display, tag)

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
