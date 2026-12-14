from datetime import datetime
from threading import Event

import numpy as np

from app.analysis.apriltags import AprilTags
from app.analysis.fake_analysis import FakeColorAnalysis
from app.analysis.napa import Napa
from app.camera.arducam_ov9782_camera import ArducamOv9782Camera
from app.camera.camera_loop import CameraLoop
from app.camera.camera_protocol import Camera
from app.camera.distortion import Distortion
from app.camera.fake_camera import FakeCamera
from app.camera.intrinsic import Intrinsic
from app.camera.no_camera import NoCamera
from app.camera.pi_gs_mjpeg_camera import PiGsMjpegCamera
from app.camera.pi_gs_yuv420_camera import PiGsYuv420Camera
from app.camera.thriftiest_camera import ThriftiestCamera
from app.camera.thrifty_camera import ThriftyCamera
from app.camera.waveshare_2mp_gmsl_camera import Waveshare2MpGmslCamera
from app.config.identity import Identity
from app.framework.looper import Looper
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.viewfinder import Viewfinder
from app.network.network_protocol import Network
from app.network.real_network import RealNetwork
from app.projection.brown_conrady import BrownConradyFactory
from app.util.timestamps import Timestamps


class LooperFactory:
    """Create a list of loopers to run based on identity."""

    @staticmethod
    def get(done: Event) -> list[Looper]:
        identity: Identity = Identity.get()
        print(f"[{datetime.now()}] *** LooperFactory for identity: {identity}")
        network: Network = RealNetwork(identity, done)
        timestamps = Timestamps(network)
        camera: Camera
        match identity:
            case Identity.BALL_DETECT:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = Waveshare2MpGmslCamera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_FRONT:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = ThriftiestCamera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CLIMB_LEFT:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = PiGsMjpegCamera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network),
                        done,
                    )
                ]
            case Identity.SHOOTER:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = PiGsYuv420Camera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network),
                        done,
                    )
                ]

            case Identity.CLIMB_RIGHT:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = ThriftyCamera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network),
                        done,
                    )
                ]

            case Identity.COLOR_DETECT_1:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = ArducamOv9782Camera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network),
                        done,
                    )
                ]
            case Identity.DESKTOP:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [1000, 0.0, 960],
                            [0.0, 1000, 540],
                            [0, 0, 1],
                        ]
                    ),
                    np.array([-0.1, 0, 0, 0]),
                    0.5,
                )
                # note matching distortion coefficients
                camera = FakeCamera(
                    "images/tag_and_board.jpg", projection_factory, (1920, 1080), -0.1
                )
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.SIM0:
                camera = NoCamera()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.FUNNEL:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = FakeCamera(
                    "images/tag_and_board.jpg", projection_factory, (5504, 3096), 0
                )
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network),
                        done,
                    )
                ]

            case _:
                projection_factory = BrownConradyFactory(
                    Intrinsic(identity).get(),
                    Distortion(identity).get(),
                    0.5,
                )
                camera = PiGsMjpegCamera(identity, 0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]
