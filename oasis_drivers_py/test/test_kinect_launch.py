################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from unittest.mock import Mock
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.hardware.kinect import intel_gpu_index
from oasis_drivers.launch.driver_descriptions import DriverDescriptions


def test_device_indices_include_unavailable_and_cpu_devices() -> None:
    report: str = """
[POCL/0] CL_DEVICE_TYPE CL_DEVICE_TYPE_CPU
[POCL/0] CL_DEVICE_VENDOR_ID 0x8086
[POCL/0] CL_DEVICE_AVAILABLE CL_TRUE
[OTHER/0] CL_DEVICE_TYPE CL_DEVICE_TYPE_GPU
[OTHER/0] CL_DEVICE_VENDOR_ID 0x1002
[OTHER/0] CL_DEVICE_AVAILABLE CL_TRUE
[INTEL/0] CL_DEVICE_TYPE CL_DEVICE_TYPE_GPU
[INTEL/0] CL_DEVICE_VENDOR_ID 0x8086
[INTEL/0] CL_DEVICE_AVAILABLE CL_FALSE
"""
    assert intel_gpu_index(report) is None
    report += """
[INTEL/1] CL_DEVICE_VENDOR_ID 0x8086
[INTEL/1] CL_DEVICE_TYPE CL_DEVICE_TYPE_GPU
[INTEL/1] CL_DEVICE_AVAILABLE CL_TRUE
"""
    assert intel_gpu_index(report) == 3


@pytest.mark.parametrize("device", [None, 2])
def test_kinect_launch_sets_both_backends(device: int | None) -> None:
    prefix: str = "oasis_drivers.launch.driver_descriptions"
    with patch(f"{prefix}.kinect_opencl_device", return_value=device):
        with patch(f"{prefix}.Node") as node:
            DriverDescriptions.add_kinect_v2(Mock(spec=LaunchDescription), "hallway")
    settings: dict[str, str | int] = node.call_args.kwargs["parameters"][0]
    method: str = "cpu" if device is None else "opencl"
    assert settings["depth_method"] == settings["reg_method"] == method
    assert settings.get("depth_device") == settings.get("reg_device") == device
