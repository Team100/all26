import unittest
from threading import Event

from app.config.identity import Identity
from app.framework.looper import Looper
from app.framework.looper_factory import LooperFactory


class LooperFactoryTest(unittest.TestCase):
    def test0(self) -> None:
        done: Event = Event()
        # example that doesn't use unavailable libraries
        l1: list[Looper] = LooperFactory.get(Identity.SIM0, done)
        self.assertEqual(1, len(l1))
        l1[0].stop()
