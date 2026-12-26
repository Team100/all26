import dataclasses
import math

from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type:ignore
@dataclasses.dataclass
class Unit3d:
    """See lib.geometry.s2.Unit3d.java"""

    x: wpistruct.double
    y: wpistruct.double
    z: wpistruct.double

    def __init__(self, x: float, y: float, z: float) -> None:
        h = math.sqrt(x * x + y * y + z * z)
        if h < 1e-9:
            raise ValueError()
        self.x = x / h
        self.y = y / h
        self.z = z / h
