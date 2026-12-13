################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from typing import Any
from unittest.mock import patch

import pytest

from oasis_drivers.launch.driver_descriptions import DriverDescriptions


@pytest.mark.parametrize("zone", ["falcon", "station"])
def test_planar_camera_has_one_h264_source(zone: str) -> None:
    with patch("oasis_drivers.launch.driver_descriptions.ComposableNode") as node:
        DriverDescriptions.add_ros2_camera([], zone, "YUV420", [640, 480], "")
    params: dict[str, Any] = node.call_args.kwargs["parameters"][0]
    assert params["planar_video"]
    assert params[f"{zone}.image_raw.enable_pub_plugins"] == [
        "image_transport/raw",
        "image_transport/compressed",
        "image_transport/h265",
    ]
