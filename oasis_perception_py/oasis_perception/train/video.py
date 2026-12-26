################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fixed-camera inputs and pixel layout for train observation."""

from collections.abc import Buffer
from typing import NamedTuple

import numpy as np


class EncodedCamera(NamedTuple):
    """Original packet and calibration topics relative to /oasis."""

    image: str
    transport: str
    calibration: str
    publisher: str

    @property
    def packets(self) -> str:
        return f"{self.image}/{self.transport}"


STATION: EncodedCamera = EncodedCamera(
    "station/image_raw",
    "h264",
    "station/image_raw/h264/camera_info",
    "camera_ros_station",
)
DESK: EncodedCamera = EncodedCamera(
    "desk/image_raw", "h265", "desk/camera_info", "avfoundation_camera"
)
FALCON: EncodedCamera = EncodedCamera(
    "falcon/image_raw", "h264", "falcon/image_raw/h264/camera_info", "camera_ros_falcon"
)
HALLWAY: EncodedCamera = EncodedCamera(
    "hallway/hd/image_color", "h265", "hallway/hd/camera_info", "hallway_color_hevc"
)


class CameraFeed(NamedTuple):
    """Topics relative to /oasis and the transport on the original wire feed."""

    source: str
    transport: str
    camera_info: str
    decoded: str


FIXED_CAMERAS: dict[str, CameraFeed] = {
    "hallway": CameraFeed(
        HALLWAY.image,
        HALLWAY.transport,
        HALLWAY.calibration,
        "vision/hallway/hd/image_color",
    ),
    "station": CameraFeed(
        STATION.image,
        STATION.transport,
        STATION.calibration,
        "vision/station/sd/image_raw",
    ),
}


def decoded_bgr(
    data: Buffer,
    encoding: str,
    height: int,
    width: int,
    step: int,
    shape: tuple[int, int],
) -> np.ndarray:
    """Return a view of the calibrated BGR raster, excluding row padding."""
    if encoding != "bgr8" or (height, width) != shape:
        raise ValueError("Unexpected decoded camera format or dimensions")
    pixels: np.ndarray = np.frombuffer(data, np.uint8)
    if step < width * 3 or pixels.size != height * step:
        raise ValueError("Invalid decoded camera row stride or buffer length")
    return pixels.reshape(height, step)[:, : width * 3].reshape(height, width, 3)
