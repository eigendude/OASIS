################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import subprocess
from pathlib import Path
from unittest.mock import Mock
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.hardware.kinect import intel_gpu_index
from oasis_drivers.hardware.kinect import kinect_opencl_device
from oasis_drivers.hardware.kinect import supports_opencl_registration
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
    assert intel_gpu_index(report) is None
    report += "[INTEL/1] CL_DEVICE_COMPILER_AVAILABLE CL_TRUE\n"
    assert intel_gpu_index(report) == 3


@pytest.mark.parametrize(
    ("device", "registration", "depth_method", "reg_method"),
    [
        (None, True, "cpu", "cpu"),
        (2, False, "opencl", "cpu"),
        (2, True, "opencl", "opencl"),
    ],
)
def test_kinect_launch_sets_both_backends(
    device: int | None, registration: bool, depth_method: str, reg_method: str
) -> None:
    prefix: str = "oasis_drivers.launch.driver_descriptions"
    with (
        patch(f"{prefix}.kinect_opencl_device", return_value=device),
        patch(f"{prefix}.supports_opencl_registration", return_value=registration),
        patch(f"{prefix}.Node") as node,
    ):
        DriverDescriptions.add_kinect_v2(Mock(spec=LaunchDescription), "hallway")
    settings: dict[str, str | int] = node.call_args.kwargs["parameters"][0]
    assert settings["depth_method"] == depth_method
    assert settings["reg_method"] == reg_method
    assert settings.get("depth_device") == device
    assert settings.get("reg_device") == (device if reg_method == "opencl" else None)


def test_registration_uses_the_installed_package_version(tmp_path: Path) -> None:
    manifest: Path = tmp_path / "share/kinect2_registration/package.xml"
    with patch.dict("os.environ", AMENT_PREFIX_PATH=str(tmp_path)):
        assert not supports_opencl_registration()
        manifest.parent.mkdir(parents=True)
        for version, supported in (("0.0.1", False), ("0.0.2", True), ("0.1.0", True)):
            manifest.write_text(f"<package><version>{version}</version></package>")
            assert supports_opencl_registration() == supported


def test_launch_handles_missing_sdk_and_icd(tmp_path: Path) -> None:
    header: Path = tmp_path / "include/libfreenect2/config.h"
    with (
        patch("oasis_drivers.hardware.kinect.sys.platform", "linux"),
        patch.dict("os.environ", AMENT_PREFIX_PATH=str(tmp_path)),
        patch("subprocess.check_output") as clinfo,
    ):
        assert kinect_opencl_device() is None
        header.parent.mkdir(parents=True)
        header.write_text("/* #undef LIBFREENECT2_WITH_OPENCL_SUPPORT */")
        assert kinect_opencl_device() is None
        clinfo.assert_not_called()
        header.write_text("#define LIBFREENECT2_WITH_OPENCL_SUPPORT\n")
        clinfo.side_effect = subprocess.TimeoutExpired("clinfo", 5)
        assert kinect_opencl_device() is None
        clinfo.assert_called_once()
