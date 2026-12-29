################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Opt-in observation only. Not launched by any resident or tracker."""

from __future__ import annotations

import time
from collections.abc import Callable

from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String

from oasis_control.measurement.contact_stream import Contact
from oasis_control.measurement.contact_stream import ContactStream


def subscribe(
    node: Node, stream: ContactStream, record: Callable[[str, int, str], None]
) -> None:
    """Log original payload, receiver Unix ns and shadow ingest outcome."""

    def receive(msg: String) -> None:
        receipt: int = time.time_ns()
        try:
            result: str = stream.ingest(Contact.parse(msg.data, receipt))
        except (KeyError, ValueError, TypeError, OverflowError):
            result = "malformed"
        record(msg.data, receipt, result)

    # Match the compact publisher's volatile best-effort queue
    qos: QoSProfile = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(String, "/station/optical/contact", receive, qos)
