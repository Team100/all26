# pylint: disable=C0103,C0114,E0401,E1101,R0801,R0903,R0914,W0613,W0702
from datetime import datetime
from pathlib import Path
from typing import override

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray
from ultralytics import YOLO

from app.analysis.analysis_protocol import ColorAnalysis
from app.camera.camera_protocol import Camera
from app.dashboard.display_util import DisplayUtil
from app.network.network_protocol import Network
from app.network.target import Target
from app.network.unit3d import Unit3d

DEBUG = False


class Balls(ColorAnalysis):
    """A wrapper for OpenCV target finding."""

    def __init__(
        self,
        cam: Camera,
        network: Network,
    ) -> None:
        """
        Finds yellow balls

        :cam: camera implementation
        :network: to send results

        """
        print(f"[{datetime.now()}] *** ColorAnalysis: Blobs")
        self._proj = cam.get_projection()
        self._target_sender = network.get_target_sender()

        # specify the type hint
        self._model: YOLO | None
        try:
            pi_path = "/home/pi/models/ball-detection_ncnn_model"
            test_path = "./models/ball-detection_ncnn_model"
            if Path(pi_path).exists():
                self._model = YOLO(pi_path, task="detect")
            elif Path(test_path).exists():
                self._model = YOLO(test_path, task="detect")
            else:
                raise FileNotFoundError("no model found")
        except:  # noqa: E722
            self._model = None
            print(f"[{datetime.now()}] " + "Model loading failed")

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

        if self._model is None:
            print("no model loaded")
            return

        result = self._model.predict(  # type: ignore
            source=img, imgsz=512, conf=0.5, verbose=False
        )[0]

        K = self._proj.K()
        fx = K[0, 0]
        fy = K[1, 1]
        f = max(fx, fy)
        cx = K[0, 2]
        cy = K[1, 2]

        boxes: NDArray[np.float32] = result.boxes.xywh  # type: ignore

        targets: list[Target] = []
        u: float
        v: float
        w: float
        h: float
        for u, v, w, h in boxes.tolist():
            xprime: float = (u - cx) / fx
            yprime: float = (v - cy) / fy

            if DEBUG:
                print(f"xprime {xprime} yprime {yprime}")

            row_timestamp_us: int = servertime + self._proj.row_delay_us(
                (xprime, yprime)
            )

            bearing = Unit3d(xprime, yprime, 1)

            length = max(w, h)
            # apparent size of the target; roughly the angle subtended
            size = length / f

            targets.append(Target(row_timestamp_us, bearing, size))

            center = (int(u), int(v))
            extent = (int(w), int(h))
            color = (0, 255, 0)
            DisplayUtil.rectangle(img_display, center, extent, color)

        if targets:
            # only send if there's anything to say
            self._target_sender.send(targets)
