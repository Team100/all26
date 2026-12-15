import unittest

import numpy as np

from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.projection.mrcal import Mrcal, MrcalFactory  # type: ignore


class MrcalTest(unittest.TestCase):
    def test_undistort(self) -> None:
        proj_factory = MrcalFactory("projection/mrcal/photonvision.cameramodel")
        camera = FakeCamera(load("images/big_sharp.png", (1600, 896), 0), proj_factory)
        proj = proj_factory.get(1600, 896)
        img = proj.undistort(camera._img)  # pyright: ignore[reportPrivateUsage]
        print(img.shape)  # type: ignore

    def test_cov(self) -> None:
        proj = Mrcal("projection/mrcal/photonvision.cameramodel")
        # imager is 1600x896
        cov = np.array([[1.0, 0.0], [0.0, 1.0]])
        # undistorted pixels, (u', v')
        # use pixel values larger than the imager to be sure we're sampling the right map.
        pairs = np.array(
            [
                [[920, 690]],  # center
                [[100, 100]],  # upper left
                [[1610, 100]],  # upper right
                [[1610, 901]],  # lower right
                [[100, 901]],  # lower left
            ]
        )
        covprime = proj.cov(cov, pairs)
        print(f"covprime:\n{covprime}")

    def test_factory(self) -> None:
        factory = MrcalFactory("projection/mrcal/photonvision.cameramodel")
        factory.get(1600, 896)
