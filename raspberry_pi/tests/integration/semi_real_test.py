import time
import unittest
from threading import Event, Thread

import numpy as np

from app.analysis.apriltags import AprilTags
from app.analysis.balls import Balls
from app.analysis.blobs import Blobs
from app.camera.camera_loop import CameraLoop
from app.camera.camera_protocol import Camera
from app.camera.fake_camera import FakeCamera
from app.camera.thriftiest_camera import ThriftiestCamera
from app.camera.util import load
from app.config.identity import Identity
from app.dashboard.display_protocol import Display
from app.dashboard.fake_display import FakeDisplay
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.interpreter_protocol import Interpreter
from app.network.network_protocol import Network
from app.network.real_network import RealNetwork
from app.projection.no_projection import NoProjectionFactory


class SemiRealTest(unittest.TestCase):
    """Tests that actually run the whole thing for a long time,
    so you can see it working."""

    @unittest.skip("requires loopback")
    def test_loopback(self) -> None:
        """Publish a loopback image and read it.

        set up a loopback on video10:
        sudo modprobe v4l2loopback video_nr=10 card_label="Test"

        publish to it:
        ffmpeg -loop 1 -re -i fuel.png -f v4l2 -pix_fmt yuv420p /dev/video10

        remove it:
        sudo modprobe -r v4l2loopback
        """
        done: Event = Event()  # to shut down all threads

        # unknown uses localhost for the server
        identity: Identity = Identity.SIM0

        display: Display = FakeDisplay()
        camera: Camera = ThriftiestCamera(0, NoProjectionFactory())
        network: Network = RealNetwork(identity, done)
        interpreter: Interpreter = DualInterpreter(
            display,
            network,
            AprilTags(camera.get_projection(), network),
            Balls(camera, network),
        )
        camera_loop: CameraLoop = CameraLoop(camera, interpreter, done)
        thread: Thread = Thread(target=camera_loop.run)
        thread.start()
        # run for a minute
        time.sleep(60)
        done.set()
        # looper.run will return when done, so wait for that.
        thread.join()

    @unittest.skip("this test takes too long")
    def test_end_to_end(self) -> None:
        """Use a fake image with a real network, and run
        for awhile, to test the listener part (in Java).
        This works just like main().
        The file it uses shows tag 1 in a position mostly yawed
        to the left.  In 2026 this tag was around 3/4 of the
        way down the field, near the left side, facing back
        towards the baseline, so the correct robot position is
        about a half meter away, facing about 45 degrees to the
        right."""
        done: Event = Event()  # to shut down all threads

        # unknown uses localhost for the server
        identity: Identity = Identity.SIM0
        display: Display = FakeDisplay()
        camera: Camera = FakeCamera(
            load("images/tag_and_board.jpg", (1100, 620), -0.2), NoProjectionFactory()
        )
        network: Network = RealNetwork(identity, done)
        interpreter: Interpreter = DualInterpreter(
            display,
            network,
            AprilTags(camera.get_projection(), network),
            None,
        )
        camera_loop: CameraLoop = CameraLoop(camera, interpreter, done)
        thread: Thread = Thread(target=camera_loop.run)
        thread.start()
        time.sleep(60)
        done.set()
        # looper.run will return when done, so wait for that.
        thread.join()

    @unittest.skip("this test takes too long")
    def test_end_to_end_blob(self) -> None:
        """Use a fake image with a real network, and run
        for awhile, to test the listener part (in Java).
        This works just like main().
        The file it uses shows tag 1 in a position mostly yawed
        to the left.  In 2026 this tag was around 3/4 of the
        way down the field, near the left side, facing back
        towards the baseline, so the correct robot position is
        about a half meter away, facing about 45 degrees to the
        right."""
        done: Event = Event()  # to shut down all threads

        # unknown uses localhost for the server
        identity: Identity = Identity.SIM0
        display: Display = FakeDisplay()
        camera: Camera = FakeCamera(
            load("images/blob.jpg", (1100, 620), -0.2), NoProjectionFactory()
        )
        network: Network = RealNetwork(identity, done)

        object_lower = np.array((0, 50, 100))
        object_higher = np.array((30, 255, 255))
        interpreter: Interpreter = DualInterpreter(
            display,
            network,
            None,
            Blobs(camera.get_projection(), network, object_lower, object_higher),
        )
        camera_loop: CameraLoop = CameraLoop(camera, interpreter, done)
        thread: Thread = Thread(target=camera_loop.run)
        thread.start()
        time.sleep(60)
        done.set()
        # looper.run will return when done, so wait for that.
        thread.join()

    @unittest.skip("this test takes too long")
    def test_end_to_end_both(self) -> None:
        """Use a fake image with a real network, and run
        for awhile, to test the listener part (in Java).
        This works just like main().
        The file it uses shows tag 1 in a position mostly yawed
        to the left.  In 2026 this tag was around 3/4 of the
        way down the field, near the left side, facing back
        towards the baseline, so the correct robot position is
        about a half meter away, facing about 45 degrees to the
        right."""
        done: Event = Event()  # to shut down all threads

        # unknown uses localhost for the server
        identity: Identity = Identity.SIM0
        display: Display = FakeDisplay()
        camera: Camera = FakeCamera(
            load("images/blob.jpg", (1100, 620), -0.2), NoProjectionFactory()
        )
        network: Network = RealNetwork(identity, done)

        object_lower = np.array((0, 50, 100))
        object_higher = np.array((30, 255, 255))
        interpreter: Interpreter = DualInterpreter(
            display,
            network,
            AprilTags(camera.get_projection(), network),
            Blobs(camera.get_projection(), network, object_lower, object_higher),
        )
        camera_loop: CameraLoop = CameraLoop(camera, interpreter, done)
        thread: Thread = Thread(target=camera_loop.run)
        thread.start()
        time.sleep(60)
        done.set()
        # looper.run will return when done, so wait for that.
        thread.join()
