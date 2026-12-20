import unittest

from app.network.blip import Blip
from app.network.fake_network import FakeNetwork
from app.network.fix import Fix


class FakeNetworkTest(unittest.TestCase):
    def test_double(self) -> None:
        network = FakeNetwork()
        sender = network.get_double_sender("foo")
        sender.send(1)
        self.assertEqual(1, network.doubles[0])

    def test_blip(self) -> None:
        network = FakeNetwork()
        sender = network.get_blip_sender()
        sender.send(
            [
                Blip(
                    0,
                    0,
                    Fix(0, 0, 0, 0, 0, 0, 0),
                    Fix(0, 1, 1, 0, 0, 0, 0),
                    Fix(0, 2, 2, 0, 0, 0, 0),
                    Fix(0, 3, 3, 0, 0, 0, 0),
                )
            ]
        )
        b: Blip = network.blips[0]
        self.assertEqual(1, b.fix1.x)
