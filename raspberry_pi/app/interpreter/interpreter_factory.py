# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0903,R0911,R0913,R0917,W2301
from datetime import datetime

from app.analysis.apriltags import AprilTags
from app.analysis.fake_analysis import FakeColorAnalysis
from app.analysis.napa import Napa
from app.camera.camera_protocol import Camera
from app.config.identity import Identity
from app.dashboard.display_protocol import Display
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.interpreter_protocol import Interpreter
from app.interpreter.viewfinder import Viewfinder
from app.network.network_protocol import Network
from app.util.timestamps import Timestamps

USE_NULL: bool = False


class InterpreterFactory:
    @staticmethod
    def get(
        identity: Identity,
        cam: Camera,
        display1: Display,
        display2: Display,
        network: Network,
        timestamps: Timestamps,
    ) -> Interpreter:
        print(f"[{datetime.now()}] *** InterpreterFactory for identity: {identity}")
        if USE_NULL:
            # For testing.
            return Viewfinder(display1, display2, network)

        match identity:
            case Identity.FUNNEL:
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    Napa(network),
                    None,
                )
            # case Identity.GAME_PIECE:
            #     return DualInterpreter(
            #         cam,
            #         display1,
            #         display2,
            #         network,
            #         timestamps,
            #         None,
            #         Balls(cam, network),
            #     )
            case (
                # Identity.DEV
                # | Identity.DIST_TEST
                # | Identity.LEFTAMP
                # |
                Identity.CAMERA_BACK
                # | Identity.JOELS_TEST
                # | Identity.RIGHTAMP
                | Identity.SHOOTER
                | Identity.CLIMB_LEFT
                | Identity.CLIMB_RIGHT
                # | Identity.SWERVE_RIGHT
                # | Identity.SWERVE_LEFT
            ):
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    Napa(network),
                    None,
                )
            case (
                Identity.CAMERA_FRONT
                #   | Identity.DEV2
                | Identity.BALL_DETECT
            ):
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    Napa(network),
                    # AprilTags(identity, cam, network),
                    FakeColorAnalysis(),
                )
            case Identity.CAMERA_2A:
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    AprilTags(identity, cam, network),
                    None,
                )
            case Identity.COLOR_DETECT_1:
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    Napa(network),
                    None,
                )
            case _:
                return DualInterpreter(
                    cam,
                    display1,
                    display2,
                    network,
                    timestamps,
                    Napa(network),
                    None,
                )
