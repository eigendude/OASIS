################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Forward serialized camera packets only while downstream readers match."""

import rclpy
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
from rclpy.event_handler import PublisherEventCallbacks
from rclpy.event_handler import QoSPublisherMatchedInfo
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import Subscription


def connect(node: Node) -> None:
    """Share a single upstream reader across all matched consumers."""
    reader: Subscription[FFMPEGPacket] | None = None

    def matched(event: QoSPublisherMatchedInfo) -> None:
        nonlocal reader
        if event.current_count > 0:
            if reader is None:
                reader = node.create_subscription(
                    FFMPEGPacket, "input", output.publish, 5, raw=True
                )
        elif reader is not None:
            node.destroy_subscription(reader)
            reader = None

    output: Publisher[FFMPEGPacket] = node.create_publisher(
        FFMPEGPacket,
        "output",
        5,
        event_callbacks=PublisherEventCallbacks(matched=matched),
    )


def main() -> None:
    """Keep the complete serialized ROS packet, including its exposure header."""
    with rclpy.init():
        node: Node = rclpy.create_node("packet_relay")
        try:
            connect(node)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
