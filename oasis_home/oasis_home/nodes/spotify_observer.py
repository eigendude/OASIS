################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Publish Spotify state to Home Assistant MQTT Discovery and OASIS DDS."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from oasis_home.playback.spotify import Data
from oasis_home.playback.spotify import Player


def discover(client: Any, name: str, field: str, label: str, expiry: int) -> None:
    topic: str = f"oasis/room/{name}"
    config: Data = {
        "unique_id": "oasis_room_" + name,
        "name": label,
        "state_topic": topic,
        "value_template": "{{ value_json." + field + " | default('unknown', true) }}",
        "json_attributes_topic": topic,
        "expire_after": expiry,
    }
    client.publish(
        f"homeassistant/sensor/oasis_room/{name}/config",
        json.dumps(config),
        qos=1,
        retain=True,
    )


def connect(client: Any, *args: Any) -> None:
    discover(client, "spotify", "state", "OASIS Spotify", 20)
    discover(client, "output", "name", "OASIS MacBook speakers", 10)
    discover(client, "spotify_desktop", "state", "OASIS Spotify desktop event", 300)


def main() -> None:
    player: Player = Player(Path.home() / ".config/oasis/spotify.json")
    client: Any = mqtt.Client()
    client.on_connect = connect
    client.connect_async("127.0.0.1")
    client.loop_start()
    with rclpy.init(args=[]):
        node: Node = Node(
            "spotify_observer",
            namespace="/oasis/homeassistant",
            start_parameter_services=False,
        )
        room: Any = node.create_publisher(String, "room/context", 5)
        status: Any = node.create_publisher(String, "spotify/status", 5)
        previous: Data = {}

        def mac(msg: String) -> None:
            data: Data = json.loads(msg.data)
            kind: str = data.get("kind", "")
            if kind not in {"output", "spotify_desktop"}:
                return
            # Keep the device label verbatim and never infer TV volume
            key: Data = {k: v for k, v in data.items() if k != "stamp_ns"}
            if (
                key != previous.get(kind)
                or time.monotonic() - previous.get(kind + "_at", 0) > 4
            ):
                previous[kind] = key
                previous[kind + "_at"] = time.monotonic()
                client.publish("oasis/room/" + kind, msg.data)

        def poll() -> None:
            row: Data = player.current()
            row.setdefault("stamp_ns", time.time_ns())
            row.update(host="homeassistant", kind="spotify")
            value: str = json.dumps(row)
            room.publish(String(data=value))
            status.publish(String(data=value))
            client.publish("oasis/room/spotify", value)

        node.create_subscription(String, "/oasis/macbook/room/context", mac, 5)
        node.create_timer(3.0, poll)
        try:
            rclpy.spin(node)
        finally:
            client.disconnect()
            client.loop_stop()
            node.destroy_node()


if __name__ == "__main__":
    main()
