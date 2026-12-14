import unittest

from cv2.typing import MatLike

from app.camera.thriftiest_camera import ThriftiestCamera
from app.config.identity import Identity
from app.projection.no_projection import NoProjectionFactory


class V4L2CameraTest(unittest.TestCase):
    @unittest.skip("requires loopback")
    def test0(self) -> None:
        """Publish a loopback image and read it.

        set up a loopback on video10:
        sudo modprobe v4l2loopback video_nr=10 card_label="Test"

        publish to it:
        ffmpeg -loop 1 -re -i fuel.png -f v4l2 -pix_fmt yuv420p /dev/video10

        remove it:
        sudo modprobe -r v4l2loopback
        """
        identity = Identity.DEV

        camera = ThriftiestCamera(identity, 0, NoProjectionFactory())
        request = camera.capture_request()
        img: MatLike = request.color()  # type: ignore
        print(img.shape)
