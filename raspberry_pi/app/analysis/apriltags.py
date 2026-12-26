# pylint: disable=C0114,E0401,E1101,R0903
from datetime import datetime
from typing import override

import numpy as np
from cv2.typing import MatLike
from robotpy_apriltag import AprilTagDetection, AprilTagDetector

from app.analysis.analysis_protocol import MonoAnalysis
from app.apriltag.robotpy_detections import RobotPyTagDetection
from app.dashboard.display_util import DisplayUtil
from app.network.blip import Blip
from app.network.network_protocol import Network
from app.projection.projection_protocol import Projection

# Tag corners for computing homography.
SRC_POINTS = np.array([[-1, 1], [1, 1], [1, -1], [-1, -1]])
DEBUG = True

class AprilTags(MonoAnalysis):
    """A wrapper for the AprilTag detector."""

    def __init__(
        self,
        proj: Projection,
        network: Network,
    ) -> None:
        """Finds Apriltags.

        :cam: camera implementation
        :network: to send results
        """
        print(f"[{datetime.now()}] *** MonoAnalysis: AprilTags")
        self._proj = proj
        self._blip_sender = network.get_blip_sender()
        self._detector = AprilTags._get_detector()

    @override
    def analyze_mono(
        self,
        img: MatLike,
        img_display: MatLike | None,
        servertime: int,
    ) -> None:
        """Detect from img, show on img_display,
        and send corners over the network.

        :img: 8-bit mono, for detection.
        :img_display: for display, annotated with tag positions
        :servertime: drift-corrected server-time microsecond image timestamp"""

        result: list[AprilTagDetection] = self._detector.detect(img.data)

        blips: list[Blip] = []
        for tag in (RobotPyTagDetection(x) for x in result):
            if tag.hamming() > 0:
                continue

            corners = tag.corners()

            f0 = self._proj.fix(servertime, corners[0:2])
            f1 = self._proj.fix(servertime, corners[2:4])
            f2 = self._proj.fix(servertime, corners[4:6])
            f3 = self._proj.fix(servertime, corners[6:8])

            if DEBUG:
                print(f"f0 {f0}")
                print(f"f1 {f1}")
                print(f"f2 {f2}")
                print(f"f3 {f3}")

            blips.append(Blip(tag.id(), f0, f1, f2, f3))
            
            if img_display is not None:
                DisplayUtil.tag(img_display, tag)

        self._blip_sender.send(blips)

    @staticmethod
    def _get_detector() -> AprilTagDetector:
        detector = AprilTagDetector()
        config = detector.Config()
        # some of the detection steps can be done in parallel; this
        # should be the same as the number of cores on the machine,
        # which for the Raspberry Pi 5 is four.
        config.numThreads = 4
        # sharpening kernel is [0,-1,0;-1,4,-1;0,-1,0], see apriltag.c
        # this makes adjacent pixels more different.
        config.decodeSharpening = 0.0
        # this doesn't make much difference in FPS
        # config.decodeSharpening = 0.25

        # do not decimate: improves far-away (small) detections
        # config.quadDecimate = 1.0
        # this makes a huge difference in FPS
        # 1.0: 13 FPS
        # 2.0: 40 FPS
        # 4.0: 60 FPS
        # config.quadDecimate = 4.0
        config.quadDecimate = 2.0
        config.refineEdges = True

        # stddev of the blur kernel in pixels: seems to help with small tags
        config.quadSigma = 0.0

        # Write detector debug images to local storage.  Very slow.
        # config.debug = True

        detector.setConfig(config)
        qtp = detector.QuadThresholdParameters()
        # The apriltag default is 5.  WPI overrides this
        # with 300, which prevents far-away detections.
        # So set it back to 5.
        # it seems not to make much difference in FPS
        # qtp.minClusterPixels = 300
        qtp.minClusterPixels = 5
        detector.setQuadThresholdParameters(qtp)
        detector.addFamily("tag36h11")
        return detector
