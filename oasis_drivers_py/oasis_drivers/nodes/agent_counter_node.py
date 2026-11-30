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

from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import UInt64

from oasis_drivers.process.screen_sessions import count_agent_sessions


READ_PERIOD_SECONDS: float = 1.0


class AgentCounterNode(Node):
    def __init__(self) -> None:
        super().__init__("agent_counter")
        self._publisher: Publisher = self.create_publisher(UInt64, "agents", 1)
        self.create_timer(READ_PERIOD_SECONDS, self._publish_count)

    def _publish_count(self) -> None:
        try:
            count: int = count_agent_sessions()
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warning(
                f"Cannot query Screen sessions: {exc}", throttle_duration_sec=60.0
            )
            return
        self._publisher.publish(UInt64(data=count))
