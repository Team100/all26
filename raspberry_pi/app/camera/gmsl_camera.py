import subprocess
from collections.abc import Buffer, Iterator
from contextlib import AbstractContextManager
from datetime import datetime
from subprocess import CompletedProcess
from typing import override

import numpy as np
from linuxpy.video.device import (  # type: ignore
    BufferType,
    Device,
    Frame,
    VideoCapture,
)
from numpy.typing import NDArray

from app.camera.camera_base import RequestBase
from app.camera.camera_protocol import Camera, Request
from app.camera.capture_timestamp import CaptureTimestamp
from app.camera.distortion import Distortion
from app.camera.intrinsic import Intrinsic
from app.config.identity import Identity
from app.decoder.decoder_protocol import Decoder
from app.projection.projection_protocol import Projection, ProjectionFactory
from app.util.timer import Timer


class V4L2Request(RequestBase):
    def __init__(
        self,
        frame: Frame,
        fps: float,
        timestamp: CaptureTimestamp,
        decoder: Decoder,
        projection: Projection,
    ):
        super().__init__(fps, decoder, projection)
        self._frame = frame
        self._timestamp = timestamp

    @override
    def timestamp_boottime_us(self) -> int:
        timestamp_sec: float = self._frame.timestamp
        sensor_timestamp_us = int(timestamp_sec * 1e6)
        # TODO: better guess at exposure time?
        # is there any way to measure this?
        half_exposure_us = 2000
        return self._timestamp.timestamp_boottime_us2(
            sensor_timestamp_us, half_exposure_us
        )  # type: ignore

    @override
    def _buffer(self) -> AbstractContextManager[Buffer]:
        return memoryview(self._frame.data)  # type: ignore

    @override
    def release(self) -> None:
        pass


class GMSLCamera(Camera):
    """Similar to V4L2Camera but specifically for the GMSL camera."""

    def __init__(
        self,
        identity: Identity,
        num: int,
        projection_factory: ProjectionFactory,
    ) -> None:
        print(f"[{datetime.now()}] " + "*** Camera: V4L2Camera")

        size = self.get_size()
        # first run the Waveshare setup script

        result: CompletedProcess[str] = subprocess.run(
            [
                "/usr/bin/ws_camera_ctrl.sh",
                "csi1",
                "1ch",
                str(size.sensor_width),
                str(size.sensor_height),
                "UYVY8_1X16",
                "/dev/video0",
            ],
            capture_output=True,
            text=True,
            check=True,
        )

        print("WS_CAMERA_CTL STDOUT")
        print(result.stdout)
        print("WS_CAMERA_CTL STDERR")
        print(result.stderr)

        self._mtx: Intrinsic = Intrinsic(identity)
        self._dist: Distortion = Distortion(identity)

        self._num = num
        self._cam: Device = Device(f"/dev/video{num}")
        self._cam.open()

        self._print_info()

        print(f"[{datetime.now()}] *** CAPTURE FORMAT")
        format = self._cam.get_format(BufferType.VIDEO_CAPTURE)  # type: ignore
        print(format)
        print(f"width: {format.width}, height: {format.height}")  # type: ignore

        # optional size argument breaks ioctl, it needs to be 2
        self._capture: VideoCapture = VideoCapture(self._cam)

        print("VIDEO CAPTURE FORMATS")
        print(self._capture.formats())  # type: ignore

        print("VIDEO CAPTURE GET FORMAT")
        print(self._capture.get_format())

        # for a list of v4l2_fourcc codes, see
        # https://github.com/tiagocoutinho/linuxpy/blob/master/linuxpy/video/raw.py

        self._capture.set_format(  # type: ignore
            size.sensor_width,
            size.sensor_height,
            "UYVY",
        )

        # initializes the buffers
        self._capture.open()

        self._frames: Iterator[Frame] = iter(self._capture)

        self._timestamp: CaptureTimestamp = CaptureTimestamp(2.0, False, 1000)

        # nanoseconds just before the previous frame capture
        self._frame_time = Timer.time_ns()

        self._projection = projection_factory.get(
            size.sensor_width,
            size.sensor_height,
        )

        print(f"[{datetime.now()}] *** Camera setup complete")

    def _print_info(self) -> None:
        print(f"[{datetime.now()}] *** CAMERA INFO")
        print(self._cam.info)
        print(f"[{datetime.now()}] *** FORMATS")
        print(self._cam.info.formats)
        print(f"[{datetime.now()}] *** FRAME SIZES")
        for frame_size in self._cam.info.frame_sizes():  # type: ignore
            fmt = frame_size.pixel_format  # type: ignore
            i = frame_size.info  # type: ignore
            print(f"{fmt} {i}")
        print(f"[{datetime.now()}] *** BUS INFO")
        print(self._cam.info.bus_info)

    @override
    def num(self) -> int:
        return self._num

    @override
    def capture_request(self) -> Request:
        capture_start: int = Timer.time_ns()
        frame: Frame = next(self._frames)
        total_time_ms = (capture_start - self._frame_time) / 1000000
        self._frame_time = capture_start
        fps = 1000 / total_time_ms
        return V4L2Request(
            frame, fps, self._timestamp, self._decoder(), self._projection
        )

    @override
    def stop(self) -> None:
        self._cam.close()

    @override
    def get_intrinsic(self) -> NDArray[np.float32]:
        return self._mtx.get()

    @override
    def get_dist(self) -> NDArray[np.float32]:
        return self._dist.get()
