# pylint: disable=C0114,C0115,C0116,C0415,E0401,R0903
from datetime import datetime
from platform import system

from app.config.identity import Identity
from app.dashboard.display_protocol import Display


class DisplayFactory:
    @staticmethod
    def get(identity: Identity, width: int, height: int) -> Display:
        """Fake display for testing, real display for prod."""
        print(f"[{datetime.now()}] *** DisplayFactory for identity:", identity)
        # Imports are inline to avoid import errors.
        if system() == "Windows":
            from app.dashboard.windows_display import WindowsDisplay

            return WindowsDisplay("display", width, height)

        if identity == Identity.UNKNOWN:
            from app.dashboard.fake_display import FakeDisplay

            return FakeDisplay()

        from app.dashboard.linux_display import LinuxDisplay

        return LinuxDisplay("display", width, height)
