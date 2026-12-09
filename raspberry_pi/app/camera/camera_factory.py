# pylint: disable=C0114,C0115,C0116,C0415,E0401,R0903,R0911,W0707,W0719
from datetime import datetime
from sys import stderr

from app.camera.camera_protocol import Camera
from app.camera.gmsl_camera import GMSLCamera
from app.camera.no_camera import NoCamera
from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera
from app.config.identity import Identity
from app.decoder.mjpeg_decoder import MjpegDecoder
from app.decoder.uyvy_decoder import UyvyDecoder


class CameraFactory:
    """Choose a camera implementation based on identity."""

    @staticmethod
    def get(identity: Identity) -> list[Camera]:
        print(f"[{datetime.now()}] " + "*** CameraFactory for identity:", identity)
        try:
            match identity:
                case Identity.BALL_DETECT:
                    # This has the GMSL camera.
                    return [
                        GMSLCamera(
                            identity,
                            0,
                            UyvyDecoder(
                                Size(
                                    sensor_width=1920,
                                    sensor_height=1080,
                                    width=1920,
                                    height=1080,
                                )
                            ),
                        )
                    ]

                case Identity.CAMERA_FRONT:
                    # This has the Thriftiest Cam, an OV9281 USB camera.
                    return [
                        V4L2Camera(
                            identity,
                            0,
                            MjpegDecoder(
                                Size(
                                    sensor_width=1920,
                                    sensor_height=1080,
                                    width=1920,
                                    height=1080,
                                )
                            ),
                        )
                    ]

                case Identity.DESKTOP:
                    # For testing.
                    return [NoCamera()]

                case _:
                    # For MIPI-connected cameras.

                    # Rasises ImportError if we're not running on a Raspberry Pi.
                    from app.camera.picamera2_camera import Picamera2Camera

                    devices = Picamera2Camera.global_camera_info()
                    print(devices)

                    for device in devices:
                        print(
                            f"[{datetime.now()}] *** Found camera: {identity.value}-{device.number}"
                        )

                    # Raises IndexError if no camera is attached.
                    print(
                        f"[{datetime.now()}] " + "***real camera started",
                        file=stderr,
                        flush=True,
                    )
                    return [Picamera2Camera(identity, i.number) for i in devices]

        except ImportError:
            # When the picamera2 library is not available.
            from app.camera.fake_camera import FakeCamera

            print(f"[{datetime.now()}] " + "*** Fake Camera", file=stderr, flush=True)

            # These images can only be read from the filesystem,
            # not from the zip file (without more work), so they're
            # not even included in the zip file (see build.gradle)
            # 1/4 scale
            # return FakeCamera("images/tag_and_board.jpg", (1100, 620), -5)
            # full-size (huge)
            # return FakeCamera("images/tag_and_board.jpg", (5504, 3096), -0.1)
            return [FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0)]
            # return FakeCamera("images/blob.jpg")

        except IndexError:
            # When no camera is attached.
            raise Exception("IndexError in CameraFactory")  # noqa: TRY002
