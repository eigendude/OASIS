# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Additional camera switch checks using the existing maintenance subscription."""

from typing import Any


TOPIC: str = "/oasis/station/image_raw/h264"


class CameraIdentity:
    """Bind a single series to the container and the owner's reported writer.

    Check component maps, PID start time and cgroup independently. The low
    PID bits in a default Fast DDS 3.6 prefix are a cross-check only.
    Discard the series on any error or camera restart.
    """

    def __init__(self, pid: int, owner_gid: str, started_ns: int) -> None:
        self.gid: bytes = bytes.fromhex(owner_gid)
        if (
            type(pid) is not int
            or pid <= 0
            or len(self.gid) != 16
            or self.gid[:2] != b"\x01\x0f"
            or int.from_bytes(self.gid[4:6], "little") != pid & 0xFFFF
            or started_ns <= 0
        ):
            raise ValueError("Invalid Fast DDS camera identity")
        self.last: int = started_ns
        self.count: int = 0
        self.checkpoint: int | None = None
        self.failed: bool = False

    def _require(self, valid: bool) -> None:
        if self.failed or not valid:
            self.failed = True
            raise ValueError("Invalid camera source or frame")

    def graph(self, node: Any) -> None:
        """Check the maintenance node's graph before and after sampling."""
        pubs: list[Any] = node.get_publishers_info_by_topic(TOPIC)
        self._require(
            len(pubs) == 1
            and pubs[0].node_namespace == "/oasis"
            and pubs[0].node_name == "camera_ros_station"
            and bytes(pubs[0].endpoint_gid) == self.gid
        )

    def observe(self, packet: Any, info: dict[str, Any], now_ns: int) -> bool:
        """Require eight advancing keyframes and a subsequent new exposure."""
        writer: Any = info.get("publisher_gid")
        stamp: int = packet.header.stamp.sec * 10**9 + packet.header.stamp.nanosec
        self._require(
            isinstance(writer, dict)
            and writer.get("implementation_identifier") == "rmw_fastrtps_cpp"
            and writer.get("data") == self.gid
            and packet.encoding == "h264"
            and (packet.width, packet.height) == (640, 480)
            and bool(packet.flags & 1)
            and len(packet.data) > 0
            and self.last < stamp <= now_ns
            and now_ns - stamp <= 200_000_000
        )
        self.last = stamp
        self.count += 1
        if self.count == 8:
            self.checkpoint = now_ns
        return self.checkpoint is not None and stamp > self.checkpoint
