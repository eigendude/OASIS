################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded startup for declarative bridge settings. Never replay commands."""

from __future__ import annotations

from typing import Any

import rclpy.client
import rclpy.node
import rclpy.task


def apply_setting(
    node: rclpy.node.Node, client: rclpy.client.Client, request: Any
) -> bool:
    """Set one absolute value before enabling the writer. A lost reply can
    follow a successful assignment. Resend only that identical assignment.
    """
    # A cold bridge may still be importing its ROS interfaces. Discovery
    # has a separate budget from a lost reply on an established endpoint.
    if not client.wait_for_service(timeout_sec=25.0):
        node.get_logger().error(f"Unavailable configuration service {client.srv_name}")
        return False
    for _ in range(3):
        future: rclpy.task.Future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if future.done():
            return future.exception() is None and future.result() is not None
        client.remove_pending_request(future)
        if not rclpy.ok():
            return False
        node.get_logger().warning(f"No configuration reply from {client.srv_name}")
    return False
