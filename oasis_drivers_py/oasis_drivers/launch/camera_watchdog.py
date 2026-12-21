################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Notify systemd only while Station is producing new H.264 keyframes."""

import os
import socket
import time


def fresh(stamp: int, last: int, now: int) -> bool:
    return last < stamp <= now and now - stamp < 1_000_000_000


def main() -> None:
    import rclpy
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket  # type: ignore
    from rclpy.qos import qos_profile_sensor_data

    from oasis_drivers.ros.station import local_camera_discovery
    from oasis_drivers.ros.station import spin_station

    local_camera_discovery()
    address: str = os.environ["NOTIFY_SOCKET"]
    if address.startswith("@"):
        address = "\0" + address[1:]
    rclpy.init(args=[])
    node = rclpy.create_node("station_camera_watchdog", enable_rosout=False)
    last: int = time.time_ns()
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:

        def receive(msg: FFMPEGPacket) -> None:
            nonlocal last
            t = msg.header.stamp
            stamp: int = t.sec * 10**9 + t.nanosec
            if msg.flags & 1 and len(msg.data) and fresh(stamp, last, time.time_ns()):
                sock.sendto(b"WATCHDOG=1", address)
                last = stamp

        node.create_subscription(
            FFMPEGPacket,
            "/oasis/station/image_raw/h264",
            receive,
            qos_profile_sensor_data,
        )
        spin_station(node)


if __name__ == "__main__":
    main()
