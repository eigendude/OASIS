################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local raw camera paths for the train observer and native video transports."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile

from launch_ros.descriptions import ComposableNode
from oasis_perception.train.video import CameraFeed

from oasis_drivers.launch import fastdds


def hallway_encoder() -> ComposableNode:
    """Expose only HEVC from this component. The bridge owns raw and JPEG."""
    return ComposableNode(
        namespace="/oasis",
        package="image_transport",
        plugin="image_transport::Republisher",
        name="hallway_color_hevc",
        remappings=[
            ("in", "hallway/hd/image_color"),
            ("out", "hallway/hd/image_color"),
        ],
        parameters=[
            {
                "in_transport": "raw",
                "hallway.hd.image_color.enable_pub_plugins": ["image_transport/h265"],
                "hallway.hd.image_color.h265.cv_bridge_target_format": "bgr8",
                "hallway.hd.image_color.h265.encoder_av_options": "async_depth:1",
                "hallway.hd.image_color.h265.vaapi_rgb_conversion": True,
                "hallway.hd.image_color.h265.max_b_frames": 0,
                "hallway.hd.image_color.h265.gop_size": 10,
            }
        ],
        extra_arguments=[{"use_intra_process_comms": True}],
    )


def observer_decoder(camera: str, feed: CameraFeed) -> ComposableNode:
    """Decode on Precision and keep the original camera's calibration topic."""
    prefix: str = feed.source.replace("/", ".") + "." + feed.transport
    codec: str = "h264" if feed.transport == "h264" else "hevc"
    return ComposableNode(
        namespace="/oasis",
        package="image_transport",
        plugin="image_transport::Republisher",
        name=f"train_decode_{camera}",
        remappings=[("in", feed.source), ("out", feed.decoded)],
        parameters=[
            {
                "in_transport": feed.transport,
                "out_transport": "raw",
                f"{prefix}.decoders.{codec}": f"{codec}_cuvid",
                f"{prefix}.output_encoding": "bgr8",
                f"{prefix}.decoder_av_options": "flags:+low_delay",
            }
        ],
    )


def tracker_environment() -> dict[str, str]:
    """Allow a burst of depth and video on the shared tracker UDP socket."""
    if (
        os.getenv(fastdds.LEGACY)
        or os.getenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") != "rmw_fastrtps_cpp"
    ):
        return {}
    source: Path = Path(os.getenv(fastdds.PROFILE, ""))
    if source.name != "fastdds.xml" or source.parent.parent != fastdds.profile_root():
        return {}

    tree: ET.ElementTree[ET.Element] = ET.parse(source)
    udp = tree.find(".//{*}transport_descriptor[{*}type='UDPv4']")
    if udp is None or udp.find("{*}receiveBufferSize") is not None:
        return {}
    # Linux doubles this request for kernel accounting, subject to rmem_max.
    size: int = 1 << 20
    ET.SubElement(udp, f"{{{fastdds.NS}}}receiveBufferSize").text = str(size)
    ET.register_namespace("", fastdds.NS)
    ET.indent(tree)
    target: Path = source.with_name(f"fastdds-tracker-{size}.xml")
    with NamedTemporaryFile(dir=source.parent, delete=False) as output:
        tree.write(output, encoding="utf-8", xml_declaration=True)
    os.replace(output.name, target)
    return {fastdds.PROFILE: str(target)}
