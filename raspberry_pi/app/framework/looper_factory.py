from datetime import datetime
from threading import Event

import numpy as np

from app.analysis.apriltags import AprilTags
from app.analysis.fake_analysis import FakeColorAnalysis
from app.analysis.napa import Napa
from app.camera.arducam_ov9782_camera import ArducamOv9782Camera
from app.camera.camera_loop import CameraLoop
from app.camera.camera_protocol import Camera
from app.camera.fake_camera import FakeCamera
from app.camera.no_camera import NoCamera
from app.camera.pi_gs_mjpeg_camera import PiGsMjpegCamera
from app.camera.pi_gs_yuv420_camera import PiGsYuv420Camera
from app.camera.thriftiest_camera import ThriftiestCamera
from app.camera.thrifty_camera import ThriftyCamera
from app.camera.util import load
from app.camera.waveshare_2mp_gmsl_camera import Waveshare2MpGmslCamera
from app.config.identity import Identity
from app.dashboard.display_factory import DisplayFactory
from app.framework.looper import Looper
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.viewfinder import Viewfinder
from app.network.network_protocol import Network
from app.network.real_network import RealNetwork
from app.projection.brown_conrady import BrownConradyFactory
from app.projection.mrcal import MrcalFactory
from app.projection.projection_protocol import ProjectionFactory


class LooperFactory:
    """Create a list of loopers to run based on identity.

    This is where most configuration should happen.
    """

    @staticmethod
    def get(identity: Identity, done: Event) -> list[Looper]:
        print(f"[{datetime.now()}] *** LooperFactory")
        network: Network = RealNetwork(identity, done)
        display = DisplayFactory.get(identity, 640, 480)
        camera: Camera
        projection_factory: ProjectionFactory
        match identity:
            case Identity.BALL_DETECT:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [772.2554654, 0.0, 936.0663432],
                            [0.0, 774.4490452, 620.5803715],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [-0.2131152655, 0.03758153879, -0.00323625843, 0.002365789937]
                    ),
                    0.5,
                )
                camera = Waveshare2MpGmslCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            AprilTags(camera.get_projection(), network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_2A:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [1378.681461, 0.0, 768.4795113],
                            [0.0, 1376.344836, 693.79454],
                            [0, 0, 1],
                        ]
                    ),
                    np.array([-0.0322, 0.0173, 0.0010, 0.0028]),
                    0.5,
                )
                camera = ThriftiestCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            AprilTags(camera.get_projection(), network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_FRONT:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [1378.6815, 0.0, 768.4795],
                            [0.0, 1376.3448, 693.7945],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.2961790762,
                            0.09865662084,
                            -0.0001707410996,
                            0.0002482554604,
                        ]
                    ),
                    0.5,
                )
                camera = ThriftiestCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            AprilTags(camera.get_projection(), network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_BACK:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [943.2920845, 0.0, 681.6154074],
                            [0.0, 943.3584029, 529.4306382],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
                    ),
                    0.5,
                )
                camera = ThriftiestCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            AprilTags(camera.get_projection(), network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CLIMB_LEFT:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [937.8076198, 0.0, 675.5811099],
                            [0.0, 938.9070878, 529.2441371],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.2944709861,
                            0.09625348382,
                            0.0002112286215,
                            -0.0001536884092,
                        ]
                    ),
                    0.5,
                )
                camera = PiGsMjpegCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(display, network),
                        done,
                    )
                ]
            case Identity.SHOOTER:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [937.5578917, 0.0, 674.2476937],
                            [0.0, 932.0791377, 528.6425504],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.2896588494,
                            0.08913011574,
                            -0.0003728505114,
                            0.0001180931071,
                        ]
                    ),
                    0.5,
                )
                camera = PiGsYuv420Camera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(display, network),
                        done,
                    )
                ]

            case Identity.CLIMB_RIGHT:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [937.5666656, 0.0, 735.8798376],
                            [0.0, 939.1987448, 543.5501318],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.2963480251,
                            0.1022134995,
                            -2.639191492e-05,
                            -0.0002157464781,
                        ]
                    ),
                    0.5,
                )
                camera = ThriftyCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(display, network),
                        done,
                    )
                ]

            case Identity.COLOR_DETECT_1:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [872.4186642, 0.0, 871.2316943],
                            [0.0, 967.5641454, 610.2786945],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.006934480214,
                            -0.009133184923,
                            0.0006250697999,
                            0.001300785576,
                        ]
                    ),
                    0.5,
                )
                camera = ArducamOv9782Camera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(display, network),
                        done,
                    )
                ]
            case Identity.DESKTOP:
                # projection_factory = BrownConradyFactory(
                #     np.array(
                #         [
                #             [1000, 0.0, 960],
                #             [0.0, 1000, 540],
                #             [0, 0, 1],
                #         ]
                #     ),
                #     np.array([-0.1, 0, 0, 0]),
                #     0.5,
                # )
                # projection_factory = KannalaBrandtFactory(
                #     np.array(
                #         [
                #             [1000, 0.0, 960],
                #             [0.0, 1000, 540],
                #             [0, 0, 1],
                #         ]
                #     ),
                #     np.array([-0.1, 0, 0, 0]),
                #     0.5,
                # )
                projection_factory = MrcalFactory(
                    "projection/mrcal/photonvision.cameramodel"
                )

                # note matching distortion coefficients
                # img = load("images/tag_and_board.jpg", (1920, 1080), -0.1)
                img = load("images/tag_and_board.jpg", (1600, 896), -0.1)
                camera = FakeCamera(img, projection_factory)
                tags = Napa(camera.get_projection(), network)
                # tags = AprilTags(camera.get_projection(), network)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(display, network, tags, None),
                        done,
                    )
                ]

            case Identity.SIM0:
                camera = NoCamera()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            Napa(camera.get_projection(), network),
                            None,
                        ),
                        done,
                    )
                ]

            case Identity.FUNNEL:
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [1378.6815, 0.0, 768.4795],
                            [0.0, 1376.3448, 693.7945],
                            [0, 0, 1],
                        ]
                    ),
                    np.array([-0.03226, 0.01730, 0.00105, 0.00284]),
                    0.5,
                )
                img = load("images/tag_and_board.jpg", (5504, 3096), 0)
                camera = FakeCamera(img, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(display, network),
                        done,
                    )
                ]

            case _:
                print("###########################")
                print("#                         #")
                print("#  USING DEFAULT LOOPER   #")
                print("#                         #")
                print("###########################")
                projection_factory = BrownConradyFactory(
                    np.array(
                        [
                            [944.3507484, 0.0, 693.7105365],
                            [0.0, 943.8611003, 498.1103206],
                            [0, 0, 1],
                        ]
                    ),
                    np.array(
                        [
                            -0.2883685917,
                            0.08640059653,
                            -0.0003167335742,
                            0.0004112607248,
                        ]
                    ),
                    0.5,
                )
                camera = PiGsMjpegCamera(0, projection_factory)
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            display,
                            network,
                            Napa(camera.get_projection(), network),
                            None,
                        ),
                        done,
                    )
                ]
