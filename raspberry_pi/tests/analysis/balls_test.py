import unittest

from app.analysis.balls import Balls
from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.network.fake_network import FakeNetwork
from app.network.target import Target
from app.projection.no_projection import NoProjectionFactory


class BallsTest(unittest.TestCase):
    """Tests for balls.py"""

    def test_0(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(load("images/fuel.png", None, 0), NoProjectionFactory())
        balls = Balls(camera, network)
        balls.analyze_color(camera.image(), camera.image(), 0)
        rots: list[Target] = network.targets
        self.assertEqual(1, len(rots))

        # these values are just whatever the detector spit out.
        bearing = rots[0].bearing
        size = rots[0].size
        self.assertAlmostEqual(0.342, size, delta=0.001)
        self.assertAlmostEqual(0.031, bearing.x, delta=0.001)
        self.assertAlmostEqual(0.077, bearing.y, delta=0.001)
        self.assertAlmostEqual(0.996, bearing.z, delta=0.001)
