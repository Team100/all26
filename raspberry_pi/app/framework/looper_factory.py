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
from app.camera.size import Size
from app.camera.thriftiest_camera import ThriftiestCamera
from app.camera.thrifty_camera import ThriftyCamera
from app.camera.waveshare_2mp_gmsl_camera import Waveshare2MpGmslCamera
from app.config.identity import Identity
from app.decoder.decoder_protocol import Decoder
from app.decoder.mat_decoder import MatDecoder
from app.decoder.mjpeg_decoder import MjpegDecoder
from app.decoder.uyvy_decoder import UyvyDecoder
from app.decoder.yuv420_decoder import Yuv420Decoder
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
                # This has the GMSL camera.
                decoder = UyvyDecoder(
                    Size(
                        sensor_width=1920,
                        sensor_height=1080,
                        width=1920,
                        height=1080,
                    )
                )
                camera = Waveshare2MpGmslCamera(identity, 0)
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
                # This has the Thriftiest Cam, an OV9281 USB camera.
                decoder = MjpegDecoder(
                    Size(
                        sensor_width=1920,
                        sensor_height=1080,
                        width=1920,
                        height=1080,
                    )
                )
                camera = ThriftiestCamera(identity, 0)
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
                decoder = MjpegDecoder(
                    Size(
                        sensor_width=1456,
                        sensor_height=1088,
                        width=1408,
                        height=1088,
                    )
                )
                camera = PiGsMjpegCamera(identity, 0)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]
            case Identity.SHOOTER:
                decoder = Yuv420Decoder(
                    Size(
                        sensor_width=1456,
                        sensor_height=1088,
                        width=1408,
                        height=1088,
                    )
                )
                camera = PiGsYuv420Camera(identity, 0)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case Identity.CLIMB_RIGHT:
                decoder = MjpegDecoder(
                    Size(
                        sensor_width=1600,
                        sensor_height=1304,
                        width=1600,
                        height=1304,
                    )
                )
                camera = ThriftyCamera(identity, 0)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case Identity.COLOR_DETECT_1:
                decoder = MjpegDecoder(
                    Size(
                        sensor_width=1280,
                        sensor_height=800,
                        width=1280,
                        height=800,
                    )
                )
                camera = ArducamOv9782Camera(identity, 0)
                return [
                    CameraLoop(
                        camera,
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]
            case Identity.DESKTOP:
                decoder = MatDecoder()
                return [
                    CameraLoop(
                        FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0),
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.SIM0:
                decoder = MatDecoder()
                return [
                    CameraLoop(
                        NoCamera(),
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.FUNNEL:
                decoder = MatDecoder()
                return [
                    CameraLoop(
                        FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0),
                        Viewfinder(identity, network, decoder),
                        done,
                    )
                ]

            case _:
                decoder = MatDecoder()
                return [
                    CameraLoop(
                        PiGsMjpegCamera(identity, 0),
                        DualInterpreter(
                            identity, network, timestamps, decoder, Napa(network), None
                        ),
                        done,
                    )
                ]
