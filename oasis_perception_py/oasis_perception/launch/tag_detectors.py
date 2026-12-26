################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One detector per configured family, joined at the exact exposure."""

import os
from pathlib import Path
from typing import Any

from launch_ros.descriptions import ComposableNode


def detectors(
    nodes: list[ComposableNode], name: str, topic: str, *, publish_tf: bool = True
) -> list[tuple[str, str, dict[str, Any]]]:
    """Set measured black edges for camera-local TF without filtering detections."""
    import cv2 as cv
    from ament_index_python.packages import get_package_share_directory

    custom: str = os.environ.get("OASIS_LANDMARKS", "")
    path: Path = (
        Path(custom)
        if custom
        else Path(get_package_share_directory("oasis_visualization"))
        / "config/train.yml.gz"
    )
    fs: cv.FileStorage = cv.FileStorage(str(path), cv.FILE_STORAGE_READ)
    families: dict[str, dict[int, float]] = {}
    try:
        if fs.getNode("frame").string() != "T0" or fs.getNode("format").string() != (
            "oasis.landmarks/1" if custom else "oasis.train/2"
        ):
            raise ValueError("Expected a T0 landmark survey")
        records: cv.FileNode = fs.getNode("prints")
        for i in range(records.size()):
            tag: cv.FileNode = records.at(i)
            family: str = tag.getNode("family").string()
            families.setdefault(family, {})[int(tag.getNode("id").real())] = (
                tag.getNode("size_m").real()
            )
    finally:
        fs.release()
    if not families:
        families["tag36h11"] = {}
    multi: bool = len(families) > 1
    if multi:
        nodes.append(
            ComposableNode(
                namespace="oasis",
                package="oasis_visualization",
                plugin="oasis_visualization::TagJoin",
                name=name + "_join",
                parameters=[{"families": list(families), "output": topic}],
            )
        )
    result: list[tuple[str, str, dict[str, Any]]] = []
    for family, sizes in families.items():
        params: dict[str, Any] = {"family": family.removeprefix("tag"), "size": 0.2}
        # Only pose estimation uses measured edges. Passing tag.ids to a
        # corners-only detector disables apriltag_ros regional search.
        if publish_tf and sizes:
            params.update({"tag.ids": list(sizes), "tag.sizes": list(sizes.values())})
        result.append(
            (
                "_" + family if multi else "",
                topic + "/" + family if multi else topic,
                params,
            )
        )
    return result
