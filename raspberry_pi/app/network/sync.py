import dataclasses

from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncRequest:
    """Clock sync request packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncReply:
    """Clock sync reply packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""
    rec: wpistruct.int64
    """server microseconds"""
    xmt: wpistruct.int64
    """server microseconds"""
