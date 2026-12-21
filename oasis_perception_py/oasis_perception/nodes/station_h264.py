################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Forward the Station camera bitstream before local image decoding."""

import rclpy
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher


def main() -> None:
    """Keep the complete serialized ROS packet, including its exposure header."""
    with rclpy.init():
        node: Node = rclpy.create_node("station_h264_passthrough")
        try:
            output: Publisher[FFMPEGPacket] = node.create_publisher(
                FFMPEGPacket, "sd/image_raw/h264", 5
            )
            node.create_subscription(
                FFMPEGPacket, "image_raw/h264", output.publish, 5, raw=True
            )
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
