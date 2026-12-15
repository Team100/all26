# pylint: disable=C0114,C0115,C0116,E0401,R0903,R0911
from dataclasses import dataclass


@dataclass(frozen=True, kw_only=True)
class Size:
    """Sensor width and height must be equal to one of the 'size' options
    in the list of sensor formats."""

    sensor_width: int
    sensor_height: int
    width: int
    height: int
