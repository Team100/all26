import unittest

from app.analysis.apriltags import AprilTags
from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.network.fake_network import FakeNetwork
from app.projection.no_projection import NoProjectionFactory


class AprilTagTest(unittest.TestCase):
    """Mostly tests that show the analyzer puts
    the right results on the network."""

    def test_big_sharp(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/big_sharp.png", None, 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type: ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.270, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.248, b.fix0.y, delta=0.001)

    def test_big_sharp90(self) -> None:
        """This image is rotated."""
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/big_sharp90.png", None, 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.271, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(-0.289, b.fix0.y, delta=0.001)

    def test_big_sharp_y(self) -> None:
        """This image uses the "perspective" transform in gimp."""
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/big_sharpY.png", None, 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.176, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.249, b.fix0.y, delta=0.001)

    def test_scale1(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale1.png", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.135, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.124, b.fix0.y, delta=0.001)

    def test_scale2(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale2.png", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.068, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.061, b.fix0.y, delta=0.001)

    def test_scale3(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale3.pnm", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.034, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.031, b.fix0.y, delta=0.001)

    def test_scale4(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale4.pnm", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.017, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.015, b.fix0.y, delta=0.001)

    def test_scale5(self) -> None:
        """It's kind of amazing that this one works.
        This does not work when quadDecimate is set to 4."""
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale5.pnm", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.009, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.007, b.fix0.y, delta=0.001)

    def test_scale6(self) -> None:
        """This is too small."""
        network = FakeNetwork()
        camera = FakeCamera(load("images/scale6.pnm", None, 0), NoProjectionFactory())
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(0, len(network.blips))

    def test_one_tag_found(self) -> None:
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(-0.579, b.fix0.x, delta=0.001)
        self.assertAlmostEqual(0.300, b.fix0.y, delta=0.001)

    def test_zero_tags_found(self) -> None:
        network = FakeNetwork()
        # nothing in this image
        camera = FakeCamera(
            load("images/white_square.jpg", None, 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(0, len(network.blips))

    def test_distortion(self) -> None:
        """How much distortion can there be in the image?"""
        network = FakeNetwork()

        # No distortion.
        camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), 0), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))

        # A moderate amount of distortion
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), -0.1), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(1, len(network.blips))

        # A realistic amount of distortion
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), -0.3), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(1, len(network.blips))

        # This is too much distortion, so detection fails.
        # Note: this is a truly enormous amount of distortion.
        network = FakeNetwork()
        camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), -2), NoProjectionFactory()
        )
        apriltags = AprilTags(camera.get_projection(), network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
