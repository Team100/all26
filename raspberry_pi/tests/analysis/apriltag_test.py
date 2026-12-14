import unittest

from app.analysis.apriltags import AprilTags
from app.camera.fake_camera import FakeCamera
from app.config.identity import Identity
from app.network.fake_network import FakeNetwork
from app.projection.no_projection import NoProjectionFactory


class AprilTagTest(unittest.TestCase):
    """Mostly tests that show the analyzer puts
    the right results on the network."""

    def test_big_sharp(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/big_sharp.png", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type: ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(410, b.x0, delta=1)
        self.assertAlmostEqual(814, b.y0, delta=1)

    def test_big_sharp90(self) -> None:
        """This image is rotated."""
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/big_sharp90.png", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(409, b.x0, delta=1)
        self.assertAlmostEqual(229, b.y0, delta=1)

    def test_big_sharp_y(self) -> None:
        """This image uses the "perspective" transform in gimp."""
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/big_sharpY.png", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(512, b.x0, delta=1)
        self.assertAlmostEqual(815, b.y0, delta=1)

    def test_scale1(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale1.png", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(557, b.x0, delta=1)
        self.assertAlmostEqual(679, b.y0, delta=1)

    def test_scale2(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale2.png", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(630, b.x0, delta=1)
        self.assertAlmostEqual(610, b.y0, delta=1)

    def test_scale3(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale3.pnm", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(666, b.x0, delta=1)
        self.assertAlmostEqual(578, b.y0, delta=1)

    def test_scale4(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale4.pnm", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(685, b.x0, delta=1)
        self.assertAlmostEqual(561, b.y0, delta=1)

    def test_scale5(self) -> None:
        """It's kind of amazing that this one works.
        This does not work when quadDecimate is set to 4."""
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale5.pnm", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(694, b.x0, delta=1)
        self.assertAlmostEqual(552, b.y0, delta=1)

    def test_scale6(self) -> None:
        """This is too small."""
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera("images/scale6.pnm", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(0, len(network.blips))

    def test_one_tag_found(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        camera = FakeCamera(
            "images/tag_and_board.jpg", NoProjectionFactory(), (1100, 620)
        )
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))
        b = network.blips[0]
        self.assertAlmostEqual(191, b.x0, delta=1)
        self.assertAlmostEqual(496, b.y0, delta=1)

    def test_zero_tags_found(self) -> None:
        identity = Identity.UNKNOWN
        network = FakeNetwork()
        # nothing in this image
        camera = FakeCamera("images/white_square.jpg", NoProjectionFactory())
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(0, len(network.blips))

    def test_distortion(self) -> None:
        """How much distortion can there be in the image?"""
        identity = Identity.UNKNOWN
        network = FakeNetwork()

        # No distortion.
        camera = FakeCamera(
            "images/tag_and_board.jpg", NoProjectionFactory(), (1100, 620), 0
        )
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore

        self.assertEqual(1, len(network.blips))

        # A moderate amount of distortion
        network = FakeNetwork()
        camera = FakeCamera(
            "images/tag_and_board.jpg", NoProjectionFactory(), (1100, 620), -0.1
        )
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(1, len(network.blips))

        # A realistic amount of distortion
        network = FakeNetwork()
        camera = FakeCamera(
            "images/tag_and_board.jpg", NoProjectionFactory(), (1100, 620), -0.3
        )
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
        self.assertEqual(1, len(network.blips))

        # This is too much distortion, so detection fails.
        # Note: this is a truly enormous amount of distortion.
        network = FakeNetwork()
        camera = FakeCamera(
            "images/tag_and_board.jpg", NoProjectionFactory(), (1100, 620), -2
        )
        apriltags = AprilTags(identity, camera, network)
        apriltags.analyze_mono(camera._mono, None, 0)  # type:ignore
