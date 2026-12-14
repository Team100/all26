import unittest
from threading import Event

import ntcore
from wpimath.geometry import Transform3d

from app.config.identity import Identity
from app.network.blip import Blip
from app.network.real_network import RealNetwork


class RealNetworkTest(unittest.TestCase):
    def test_send(self) -> None:
        inst = ntcore.NetworkTableInstance.getDefault()
        inst.startServer()
        sub = inst.getDoubleTopic("pi/unknown/foo").subscribe(0.0)

        done = Event()
        network = RealNetwork(Identity.UNKNOWN, done)
        sender = network.get_double_sender("foo")
        sender.send(1.0)
        self.assertEqual(1.0, sub.get())
        done.set()

    def test_send_blip(self) -> None:
        inst = ntcore.NetworkTableInstance.getDefault()
        inst.startServer()
        sub = inst.getStructArrayTopic("vision/unknown/blips", Blip).subscribe([])

        done = Event()
        network = RealNetwork(Identity.UNKNOWN, done)
        sender = network.get_blip_sender()
        sender.send(
            [
                Blip(
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    1,
                    1,
                    0,
                    0,
                    0,
                    0,
                    2,
                    2,
                    0,
                    0,
                    0,
                    0,
                    3,
                    3,
                    0,
                    0,
                    0,
                    0,
                    Transform3d(),
                )
            ]
        )
        blips = sub.get()
        self.assertEqual(1, len(blips))
        self.assertEqual(1.0, blips[0].x1)
        done.set()
