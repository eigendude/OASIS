# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Read live publisher identities without materializing unused QoS profiles."""

from __future__ import annotations

from typing import Any

from rclpy.node import Node


try:
    from rclpy.impl.implementation_singleton import rclpy_implementation as _native
except ImportError:
    _native = None


def identities(node: Node, topic: str) -> list[tuple[str, str, bytes]]:
    """Resolve remaps on the same node and read every endpoint on every call."""
    lookup: Any = getattr(_native, "rclpy_get_publishers_info_by_topic", None)
    if lookup is None or not isinstance(node, Node):
        return [
            (p.node_name, p.node_namespace, bytes(p.endpoint_gid))
            for p in node.get_publishers_info_by_topic(topic)
        ]
    # Lyrical Node._get_info_by_topic constructs TopicEndpointInfo from
    # these dictionaries. Never memoize the list, even within one scan.
    resolved: str = node.resolve_topic_name(topic)
    with node.handle:
        return [
            (p["node_name"], p["node_namespace"], bytes(p["endpoint_gid"]))
            for p in lookup(node.handle, resolved, False)
        ]
