################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Report Kodi's Train HUD selection while its camera controls stay subscribed."""

import json
import socket
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import String


DESK: str = "Skin.HasSetting(OasisTrainDesk)"
FALCON: str = "SmartHome.System(falcon).IsActive(2)"
SLAM: str = (
    "String.IsEqual(SmartHome.System(oceanplatform).Property(show_slam,bool),true)"
)
QUERIES: list[dict[str, Any]] = [
    {
        "id": 1,
        "jsonrpc": "2.0",
        "method": "XBMC.GetInfoLabels",
        "params": {"labels": ["Window.Property(xmlfile)"]},
    },
    {
        "id": 2,
        "jsonrpc": "2.0",
        "method": "XBMC.GetInfoBooleans",
        "params": {"booleans": [DESK, FALCON, SLAM]},
    },
]


def selection(replies: list[dict[str, Any]]) -> str:
    """Match TrainHUD.xml exactly. Unknown state keeps all views live."""
    results: dict[int, Any] = {r["id"]: r["result"] for r in replies}
    if results[1]["Window.Property(xmlfile)"].split("/")[-1] != "TrainHUD.xml":
        return ""
    flags: dict[str, bool] = results[2]
    if any(type(flags[k]) is not bool for k in (DESK, FALCON, SLAM)):
        return ""
    if flags[DESK] or not flags[FALCON]:
        return "desk"
    return "slam" if flags[SLAM] else "falcon"


def current_view() -> str:
    """Read both conditions from the local Kodi in one bounded request."""
    try:
        with socket.create_connection(("127.0.0.1", 9090), timeout=0.15) as stream:
            stream.sendall(json.dumps(QUERIES).encode())
            data: bytes = b""
            while len(data) < 16384:
                part: bytes = stream.recv(4096)
                if not part:
                    break
                data += part
                try:
                    return selection(json.loads(data))
                except json.JSONDecodeError:
                    continue
    except (OSError, ValueError, KeyError, AttributeError, TypeError):
        pass
    return ""


def main() -> None:
    """Publish a volatile hint. The camera workers expire it independently."""
    with rclpy.init():
        node: Node = rclpy.create_node("hud_visibility")
        output: Publisher[String] = node.create_publisher(String, "visible", 1)
        # Sample faster than the render demand timer during the 1.5 s fade.
        node.create_timer(0.1, lambda: output.publish(String(data=current_view())))
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
