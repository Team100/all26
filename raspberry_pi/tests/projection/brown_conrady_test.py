import unittest

import numpy as np

from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.projection.brown_conrady import BrownConrady, BrownConradyFactory


class BrownConradyTest(unittest.TestCase):
    def test_undistort(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        proj_factory = BrownConradyFactory(mtx, dist, 0.5)
        camera = FakeCamera(load("images/big_sharp.png", None, 0), proj_factory)
        print(f"distorted img shape {camera._img.shape}")  # type: ignore
        proj = proj_factory.get(0, 1408, 1088)
        img = proj.undistort(camera._img)  # pyright: ignore[reportPrivateUsage]
        print(f"undistorted img shape {img.shape}")  # type: ignore

        print(img.shape)  # type: ignore

    def test_cov(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            # [0, 0, 0, 0]
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        proj = BrownConrady(0, mtx, dist, 1456, 1088, 0.5)
        print(f"TEST: bigK\n{proj.K()}")

        cov = np.array([[1.0, 0.0], [0.0, 1.0]])
        # undistorted pixels, (u', v')
        pairs = np.array(
            [
                [[920, 690]],  # center
                [[100, 100]],  # upper left
                [[1800, 100]],  # upper right
                [[1800, 1300]],  # lower right
                [[100, 1300]],  # lower left
            ]
        )
        covprime = proj.cov(cov, pairs)
        print(f"covprime:\n{covprime}")

    def test_factory(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        factory = BrownConradyFactory(mtx, dist, 0.5)
        factory.get(0, 1456, 1088)

    def test_distort(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        factory = BrownConradyFactory(mtx, dist, 0.5)
        proj = factory.get(0, 1456, 1088)
        # upper-left corner, distorted
        raw_point = (0, 0)
        # undistorted
        p3d = proj.unproject(raw_point)
        # normalize to z=1
        up = (p3d[0] / p3d[2], p3d[1] / p3d[2])
        self.assertAlmostEqual(-0.936, up[0], delta=0.001)
        self.assertAlmostEqual(-0.727, up[1], delta=0.001)
        # back to distorted
        dp = proj.distort(up)
        # this should return the original.
        self.assertAlmostEqual(0, dp[0], delta=0.02)
        self.assertAlmostEqual(0, dp[1], delta=0.02)