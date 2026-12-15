################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station microphone worker. Only a live parent recorder can hold the pipe."""

from __future__ import annotations

import json
import os
import select
import socket
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Any

from oasis_control.acoustics import alsa
from oasis_control.acoustics.archive import Publish
from oasis_control.acoustics.archive import record
from oasis_control.acoustics.live import Transport
from oasis_control.acoustics.live import worker
from oasis_control.acoustics.storage import microphone_archive


def publisher(
    session: str, stack: ExitStack, topic: str = "/oasis/station/microphone"
) -> Transport:
    """Prepare discovery before approval. Only record() supplies live samples."""
    sender: Transport = Transport(session, topic)
    stack.callback(sender.finish)
    return sender


def _live(fd: int, session: str, topic: str) -> None:
    # Lower the entire process before creating any DDS threads
    os.nice(5)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    from oasis_msgs.msg import MicrophoneFlac

    with socket.socket(fileno=fd) as sock, rclpy.init(args=[]), ExitStack() as stack:
        node: Node = Node(
            "train_microphone", start_parameter_services=False, enable_rosout=False
        )
        stack.callback(node.destroy_node)
        qos: QoSProfile = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        writer: Any = node.create_publisher(MicrophoneFlac, topic + "/flac", qos)

        def flac(stamp: int, first: int, count: int, data: bytes, drops: int) -> None:
            msg: MicrophoneFlac = MicrophoneFlac()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, alsa.NS)
            msg.header.frame_id = "station_microphone"
            msg.session_id = session
            msg.sample_rate = alsa.RATE
            msg.first_frame = first
            msg.flac = data
            msg.sample_count = count
            msg.dropped_blocks = drops
            writer.publish(msg)

        worker(
            sock, sys.stdin.fileno(), lambda: writer.get_subscription_count() > 0, flac
        )


def run(path: Path, pipe: int) -> None:
    """No PCM open in standby. Parent exit or pipe closure ends the session."""
    os.nice(10)
    os.umask(0o077)
    with ExitStack() as stack:
        alsa.discover()
        send: Publish | None = None
        try:
            send = publisher(path.name, stack)
        except Exception as exc:
            print(f"Microphone publication unavailable: {exc}", file=sys.stderr)
        if os.read(pipe, 1) != b"A":
            return
        with microphone_archive(path) as folder:
            record(folder, lambda: not select.select([pipe], [], [], 0)[0], send)


if __name__ == "__main__":
    if sys.argv[1] == "--live-fd":
        _live(int(sys.argv[2]), sys.argv[3], sys.argv[4])
        sys.exit(0)
    directory: Path = Path(sys.argv[1])
    try:
        run(directory, sys.stdin.fileno())
    except Exception as error:
        (directory / "microphone-error.json").write_text(
            json.dumps({"error": str(error)})
        )
