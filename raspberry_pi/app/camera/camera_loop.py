# pylint: disable=C0114,C0115,C0116,E0401,R0903
from datetime import datetime
from threading import Event
from typing import override

from app.camera.camera_protocol import Camera
from app.framework.looper import Looper
from app.interpreter.interpreter_protocol import DropFrame, Interpreter


class CameraLoop(Looper):
    """Capture a request, interpret it, release it, repeat."""

    def __init__(
        self,
        camera: Camera,
        interpreter: Interpreter,
        done: Event,
    ) -> None:
        super().__init__(done)
        print(f"[{datetime.now()}] " + "*** Looper: CameraLoop")
        self._interpreter: Interpreter = interpreter
        self._camera: Camera = camera

    @override
    def execute(self) -> None:
        req = self._camera.capture_request()
        try:
            self._interpreter.interpret(req)
        except DropFrame:
            print("dropped frame")
        finally:
            req.release()

    @override
    def end(self) -> None:
        self._camera.stop()
