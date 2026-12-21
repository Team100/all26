import unittest

import numpy as np

from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.projection.mrcal import Mrcal, MrcalFactory  # type: ignore


class MrcalTest(unittest.TestCase):
    def test_undistort(self) -> None:
        proj_factory = MrcalFactory("projection/mrcal/photonvision.cameramodel")
        camera = FakeCamera(load("images/big_sharp.png", (1600, 896), 0), proj_factory)
        proj = proj_factory.get(0, 1600, 896)
        img = proj.undistort(camera._img)  # pyright: ignore[reportPrivateUsage]
        print(img.shape)  # type: ignore

    def test_cov(self) -> None:
        proj = Mrcal(0, "projection/mrcal/photonvision.cameramodel")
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
        factory.get(0, 1600, 896)

    def test_distort(self) -> None:
        factory = MrcalFactory("projection/mrcal/photonvision.cameramodel")
        proj = factory.get(0, 1600, 896)
        # upper-left corner, distorted
        raw_point = (0, 0)
        # undistorted
        p3d = proj.unproject(raw_point)
        # normalize to z=1
        up = (p3d[0] / p3d[2], p3d[1] / p3d[2])
        self.assertAlmostEqual(-0.685, up[0], delta=0.001)
        self.assertAlmostEqual(-0.387, up[1], delta=0.001)
        # back to distorted
        dp = proj.distort(up)
        # this should return the original.
        self.assertAlmostEqual(0, dp[0], delta=0.001)
        self.assertAlmostEqual(0, dp[1], delta=0.001)
