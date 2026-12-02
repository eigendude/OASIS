################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Publish the live agent-owned Screen session count."""

import subprocess

from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import UInt64

from oasis_drivers.process.screen_sessions import AgentCounts
from oasis_drivers.process.screen_sessions import read_agent_counts


READ_PERIOD_SECONDS: float = 1.0


class AgentMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("agent_monitor")
        self._publisher: Publisher = self.create_publisher(UInt64, "agents", 1)
        self._general: Publisher = self.create_publisher(UInt64, "agents/general", 1)
        self._sleeper: Publisher = self.create_publisher(UInt64, "agents/sleeper", 1)
        self._status: Publisher = self.create_publisher(UInt64, "agents/status", 1)
        self._health: Publisher = self.create_publisher(UInt64, "agents/health", 1)
        self.create_timer(READ_PERIOD_SECONDS, self._publish_count)

    def _publish_count(self) -> None:
        try:
            counts: AgentCounts = read_agent_counts()
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warning(
                f"Cannot query Screen sessions: {exc}", throttle_duration_sec=60.0
            )
            return
        try:
            self._publisher.publish(UInt64(data=counts.total))
            self._general.publish(UInt64(data=counts.general))
            self._sleeper.publish(UInt64(data=counts.sleeper))
            self._status.publish(UInt64(data=counts.status))
            self._health.publish(UInt64(data=counts.health))
        except rclpy_implementation.RCLError:
            if self.context.ok():
                raise
