from datetime import datetime
from threading import Event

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
from app.camera.waveshare_2mp_gmsl_camera import Waveshare2MpGmslCamera
from app.config.identity import Identity
from app.decoder.decoder_protocol import Decoder
from app.framework.looper import Looper
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.viewfinder import Viewfinder
from app.network.network_protocol import Network
from app.network.real_network import RealNetwork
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
        decoder: Decoder
        match identity:
            case Identity.BALL_DETECT:
                camera = Waveshare2MpGmslCamera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            decoder,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_FRONT:
                camera = ThriftiestCamera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            decoder,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CLIMB_LEFT:
                camera = PiGsMjpegCamera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]
            case Identity.SHOOTER:
                camera = PiGsYuv420Camera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case Identity.CLIMB_RIGHT:
                camera = ThriftyCamera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case Identity.COLOR_DETECT_1:
                camera = ArducamOv9782Camera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]
            case Identity.DESKTOP:
                camera = FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.SIM0:
                camera = NoCamera()
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.FUNNEL:
                camera = FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case _:
                camera = PiGsMjpegCamera(identity, 0)
                decoder = camera.decoder()
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]
