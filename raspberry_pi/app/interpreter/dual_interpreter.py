# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0902,R0903,R0913,R0917,W2301
from datetime import datetime
from typing import override

from app.analysis.analysis_protocol import ColorAnalysis, MonoAnalysis
from app.camera.camera_protocol import Request
from app.dashboard.display_protocol import Display
from app.dashboard.display_util import DisplayUtil
from app.interpreter.interpreter_base import InterpreterBase
from app.network.network_protocol import Network
from app.util.timestamps import Timestamps


class DualInterpreter(InterpreterBase):
    """A detector for both color and monochrome analysis."""

    def __init__(
        self,
        display: Display,
        network: Network,
        analyzer_mono: MonoAnalysis | None,
        analyzer_color: ColorAnalysis | None,
    ) -> None:
        """
        :identity: to select display
        :network: to read flags
        :analyzer_mono: for monochrome, use None if you don't need it
        :analyzer_color: for color, use None if you don't need it
        """
        super().__init__(network)
        print(f"[{datetime.now()}] *** Interpreter: DualInterpreter")
        self._display = display
        self._network = network
        self._timestamps = Timestamps(network)
        self._analyzer_mono = analyzer_mono
        self._analyzer_color = analyzer_color

        # network output for camera FPS
        self._fps = network.get_double_sender("fps")

    @override
    def interpret(self, req: Request) -> None:
        """Process both tags and objects from the BGR image."""
        #
        # Compute delay and servertime
        #
        # Capture timestamp in boottime.
        # This is the timestamp of the upper-left corner of the frame.
        timestamp_boottime_us = req.timestamp_boottime_us()

        # Microsecond age of frame.
        delay_us = Timestamps.delta_us(timestamp_boottime_us)

        # Capture timestamp in servertime.
        # This is the timestamp of the upper-left corner of the frame.
        servertime: int = self._timestamps.boot_time_to_server_time(
            timestamp_boottime_us
        )

        img_bgr = req.color() if self._analyzer_color else None
        img_mono = req.mono() if self._analyzer_mono else None

        # Image for display, ok to modify.
        # Prefer the color one.
        img_display = None
        if img_bgr is not None:
            img_display = img_bgr.copy()
        elif img_mono is not None:
            img_display = img_mono.copy()

        if img_display is None:
            return

        if self._network.calibrate():
            # Save the raw image for calibration if requested
            self.write_calibration_image(img_display)

        if img_mono is not None and self._analyzer_mono:
            self._analyzer_mono.analyze_mono(img_mono, img_display, servertime)

        if img_bgr is not None and self._analyzer_color:
            self._analyzer_color.analyze_color(img_bgr, img_display, servertime, 800)

        # Send camera FPS to network.
        fps: float = req.fps()
        self._fps.send(fps)
        self.log_temperature()

        # Must flush!  Otherwise, 100ms update rate.
        self._network.flush()

        # Do the drawing after the NT payload is written to minimize latency.
        # This is not particularly fast or important for prod.
        DisplayUtil.text(img_display, f"FPS {fps:2.0f}", (5, 5), 0)
        DisplayUtil.text(img_display, f"delay (ms) {delay_us / 1000:2.0f}", (5, 5), 1)
        self._display.put(img_display)
