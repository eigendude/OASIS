# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Synthetic maintenance samples. No graph or process access."""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from camera_identity import CameraIdentity


class TestCameraIdentity(unittest.TestCase):
    def setUp(self) -> None:
        self.writer: bytes = bytes.fromhex("010f03123456" + "ab" * 10)
        self.info: dict[str, object] = {
            "publisher_gid": {
                "implementation_identifier": "rmw_fastrtps_cpp",
                "data": self.writer,
            }
        }
        self.check: CameraIdentity = CameraIdentity(0x15634, self.writer.hex(), 1)
        self.pub: SimpleNamespace = SimpleNamespace(
            node_namespace="/oasis",
            node_name="camera_ros_station",
            endpoint_gid=list(self.writer),
        )
        self.packet: SimpleNamespace = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
            encoding="h264",
            width=640,
            height=480,
            flags=1,
            data=b"x",
        )

    def test_progress(self) -> None:
        for i in range(10):
            self.packet.header.stamp.nanosec = i * 33_000_000
            self.assertEqual(
                self.check.observe(
                    self.packet, self.info, 1_040_000_000 + i * 33_000_000
                ),
                i >= 9,
            )
        with self.assertRaises(ValueError):
            self.check.observe(self.packet, self.info, 1_337_000_000)

    def test_graph(self) -> None:
        node: MagicMock = MagicMock()
        node.get_publishers_info_by_topic.return_value = [self.pub]
        self.check.graph(node)
        for pubs in (
            [],
            [self.pub, self.pub],
            [SimpleNamespace(**(vars(self.pub) | {"node_name": "other"}))],
            [SimpleNamespace(**(vars(self.pub) | {"endpoint_gid": [1] * 16}))],
        ):
            with self.subTest(pubs=pubs), self.assertRaises(ValueError):
                node.get_publishers_info_by_topic.return_value = pubs
                CameraIdentity(0x5634, self.writer.hex(), 1).graph(node)

    def test_bad_samples(self) -> None:
        with self.assertRaises(ValueError):
            CameraIdentity(0x5635, self.writer.hex(), 1)
        for change in (
            {"data": b""},
            {"flags": 0},
            {"height": 470},
            {"encoding": "hevc"},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                packet: SimpleNamespace = SimpleNamespace(
                    **(vars(self.packet) | change)
                )
                CameraIdentity(0x5634, self.writer.hex(), 1).observe(
                    packet, self.info, 10**9
                )
        for now in (999_999_999, 1_200_000_001):
            with self.assertRaises(ValueError):
                CameraIdentity(0x5634, self.writer.hex(), 1).observe(
                    self.packet, self.info, now
                )
        with self.assertRaises(ValueError):
            self.check.observe(
                self.packet,
                {
                    "publisher_gid": {
                        "implementation_identifier": "rmw_fastrtps_cpp",
                        "data": b"x" * 16,
                    }
                },
                10**9,
            )
        with self.assertRaises(ValueError):
            self.check.observe(self.packet, self.info, 10**9)
