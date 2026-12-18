################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Single-writer client for future supervised tasks, with no automatic sends."""

from __future__ import annotations

import time
from collections.abc import Callable

from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import MessageInfo
from rclpy.subscription import Subscription

from oasis_control.traction.control import Operation
from oasis_msgs.msg import TractionCommand
from oasis_msgs.msg import TractionStatus


class TractionClient:
    """One writer per role. Call from one executor and check each decision."""

    def __init__(
        self,
        node: Node,
        on_status: (
            Callable[[TractionStatus], None] | Callable[[bytes, MessageInfo], None]
        ),
        namespace: str = "/oasis/station",
        *,
        raw_status: bool = False,
    ) -> None:
        self.publisher: Publisher[TractionCommand] = node.create_publisher(
            TractionCommand, namespace + "/traction_command", 10
        )
        self.status: Subscription[TractionStatus] = node.create_subscription(
            TractionStatus,
            namespace + "/traction_status",
            on_status,
            # Leave space for status bursts while draining raw sensor reports
            32 if raw_status else 10,
            raw=raw_status,
        )
        self._sequence: int = 0

    def send(self, operation: Operation, token: str, voltage: float = 0.0) -> int:
        """Send exactly once. Return a sequence for matching writer and status."""
        self._sequence += 1
        msg: TractionCommand = TractionCommand()
        msg.operation = int(operation)
        msg.token = token
        msg.sequence = self._sequence
        msg.voltage = float(voltage)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        self.publisher.publish(msg)
        return self._sequence
