import unittest

from app.analysis.fake_analysis import FakeColorAnalysis, FakeMonoAnalysis
from app.camera.fake_camera import FakeCamera
from app.camera.util import load
from app.dashboard.fake_display import FakeDisplay
from app.interpreter.dual_interpreter import DualInterpreter
from app.network.fake_network import FakeNetwork
from app.projection.no_projection import NoProjectionFactory


class DualInterpreterTest(unittest.TestCase):
    def test_basic(self) -> None:
        camera = FakeCamera(
            load("images/green_blob.jpg", None, 0), NoProjectionFactory()
        )
        display = FakeDisplay()
        network = FakeNetwork()
        analyzer_mono = FakeMonoAnalysis()
        analyzer_color = FakeColorAnalysis()
        interp = DualInterpreter(
            display,
            network,
            analyzer_mono,
            analyzer_color,
        )
        request = camera.capture_request()
        interp.interpret(request)
        self.assertEqual(1, analyzer_mono.count)
        self.assertEqual((600, 800), analyzer_mono.size)
        self.assertEqual(1, analyzer_color.count)
        self.assertEqual((600, 800, 3), analyzer_color.size)
