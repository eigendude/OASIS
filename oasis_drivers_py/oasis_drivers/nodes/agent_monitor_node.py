################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Publish ordered agent activity and the last completed check."""

import json
import subprocess
from time import time
from typing import Any

from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import String

from oasis_drivers.process.agent_activity import activity_snapshot
from oasis_drivers.process.agent_activity import metadata_directory
from oasis_drivers.process.screen_sessions import read_agent_sessions


READ_PERIOD_SECONDS: float = 1.0


class AgentMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("agent_monitor")
        self._activity: Publisher = self.create_publisher(
            String,
            "agents/activity",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._previous: dict[tuple[int, str], dict[str, Any]] = {}
        self.create_timer(READ_PERIOD_SECONDS, self._publish_activity)

    def _publish_activity(self) -> None:
        try:
            snapshot: dict[str, Any] = activity_snapshot(
                read_agent_sessions(), metadata_directory(), time(), self._previous
            )
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warning(
                f"Cannot query Screen sessions: {exc}", throttle_duration_sec=60.0
            )
            return
        self._activity.publish(
            String(data=json.dumps(snapshot, ensure_ascii=False, separators=(",", ":")))
        )
