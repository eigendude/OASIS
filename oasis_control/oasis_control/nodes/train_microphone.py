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
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Any

from oasis_control.acoustics import alsa
from oasis_control.acoustics.archive import Publish
from oasis_control.acoustics.archive import record
from oasis_control.acoustics.storage import microphone_archive


def publisher(session: str, stack: ExitStack) -> Publish:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    from oasis_msgs.msg import Microphone

    stack.enter_context(rclpy.init(args=[]))
    node: Node = Node(
        "train_microphone", start_parameter_services=False, enable_rosout=False
    )
    stack.callback(node.destroy_node)
    writer: Any = node.create_publisher(
        Microphone,
        "/oasis/station/microphone",
        QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
    )

    def send(stamp: int, first: int, data: bytes) -> None:
        message: Microphone = Microphone()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, alsa.NS)
        message.header.frame_id = "station_microphone"
        message.session_id = session
        message.sample_rate = alsa.RATE
        message.first_frame = first
        message.pcm = data
        writer.publish(message)

    return send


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
    directory: Path = Path(sys.argv[1])
    try:
        run(directory, sys.stdin.fileno())
    except Exception as error:
        (directory / "microphone-error.json").write_text(
            json.dumps({"error": str(error)})
        )
