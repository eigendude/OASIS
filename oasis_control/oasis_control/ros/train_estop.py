################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Engage-only service client, independent of the recorder and AI writers."""

from __future__ import annotations

import time

import rclpy
from rclpy.client import Client
from rclpy.node import Node
from rclpy.task import Future
from std_srvs.srv import Trigger


# Bound service discovery and subsequent acknowledgment separately in seconds
TIMEOUT: float = 2.0
SERVICE: str = "/oasis/station/engage_estop"


def engage() -> str:
    """Wait for an explicit Station latch acknowledgment. Never retry or clear."""
    with rclpy.init(args=[]):
        node: Node = Node(
            "train_estop", enable_rosout=False, start_parameter_services=False
        )
        try:
            client: Client[Trigger.Request, Trigger.Response] = node.create_client(
                Trigger, SERVICE
            )
            if not client.wait_for_service(timeout_sec=TIMEOUT):
                raise RuntimeError(
                    "Station E-stop service unavailable. Stop unconfirmed"
                )
            result: Future[Trigger.Response] = client.call_async(Trigger.Request())
            deadline: float = time.monotonic() + TIMEOUT
            while not result.done():
                remaining: float = deadline - time.monotonic()
                if remaining <= 0 or not rclpy.ok():
                    raise RuntimeError(
                        "Station E-stop acknowledgment missing. Stop unconfirmed"
                    )
                rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
            response: Trigger.Response | None = result.result()
            if response is None or not response.success:
                raise RuntimeError("Station did not confirm the E-stop latch")
            return response.message
        finally:
            node.destroy_node()
