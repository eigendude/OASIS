################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import runpy
import subprocess
from collections.abc import Callable
from pathlib import Path
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.hardware.kinect import intel_gpu_index
from oasis_drivers.hardware.kinect import kinect_opencl_device
from oasis_home.utils.smarthome_config import SmarthomeConfig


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


@pytest.mark.parametrize(("device", "method"), [(None, "cpu"), (2, "opencl")])
@pytest.mark.parametrize("profile", ["", "/share/fastdds.xml", "/custom.xml"])
def test_nas_launch_loads_one_bridge_with_selected_backends(
    device: int | None, method: str, profile: str
) -> None:
    launch_path: Path = Path(__file__).parents[1] / "launch" / "drivers_launch.py"
    generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
        "generate_launch_description"
    ]
    prefix: str = "oasis_drivers.launch.driver_descriptions"
    with (
        patch.object(SmarthomeConfig, "HOSTNAME", "cinder"),
        patch.dict(
            "os.environ",
            FASTDDS_DEFAULT_PROFILES_FILE=profile,
            FASTRTPS_DEFAULT_PROFILES_FILE="",
        ),
        patch(
            f"{prefix}.get_package_share_directory",
            side_effect={
                "oasis_drivers_py": "/share",
                "kinect2_bridge": "/bridge",
            }.__getitem__,
        ),
        patch(f"{prefix}.kinect_opencl_device", return_value=device),
        patch(f"{prefix}.Node") as standalone,
        patch(f"{prefix}.ComposableNode") as component,
        patch(f"{prefix}.ComposableNodeContainer") as container,
    ):
        generate()

    assert all(
        c.kwargs["package"] != "kinect2_bridge" for c in standalone.call_args_list
    )
    container.assert_called_once()
    assert container.call_args.kwargs["name"] == "camera_container_nas"
    environment: dict[str, str] = container.call_args.kwargs["additional_env"]
    if profile == "/custom.xml":
        assert "FASTDDS_DEFAULT_PROFILES_FILE" not in environment
    else:
        assert (
            environment["FASTDDS_DEFAULT_PROFILES_FILE"] == "/share/fastdds-kinect.xml"
        )
    assert (
        container.call_args.kwargs["composable_node_descriptions"]
        == [component.return_value] * 4
    )
    bridge, resize, sd, hd = [call.kwargs for call in component.call_args_list]
    assert resize["plugin"] == "image_proc::ResizeNode"
    assert resize["remappings"] == [
        ("image/image_raw", "qhd/image_color_rect"),
        ("resize/image_raw", "hd/pose_input/image_color_rect"),
    ]
    assert resize["parameters"] == [{"scale_width": 0.5, "scale_height": 0.5}]
    for renderer, resolution in ((sd, "sd"), (hd, "hd")):
        hd_stream: bool = resolution == "hd"
        assert renderer["parameters"] == [
            {
                "presentation_delay_ms": 67 if hd_stream else 33,
                "max_pose_age_ms": 300 if hd_stream else 150,
                "confirm_new_pose": hd_stream,
                "pose_image.h265.cv_bridge_target_format": "bgr8",
                "pose_image.h264.cv_bridge_target_format": "bgr8",
                "pose_image.h264.max_b_frames": 0,
                "pose_image.h264.encoder": "h264_vaapi" if hd_stream else "libx264",
                "pose_image.h264.vaapi_rgb_conversion": hd_stream,
                "pose_image.h264.encoder_av_options": (
                    "async_depth:1"
                    if hd_stream
                    else "preset:ultrafast,tune:zerolatency,x264-params:threads=4"
                ),
            }
        ]
        assert renderer["package"] == "oasis_visualization"
        assert renderer["plugin"] == "oasis_visualization::DepthPoseRenderer"
        assert renderer["namespace"] == f"/oasis/hallway/{resolution}"
        assert renderer["remappings"] == [("image", "image_depth_rect_viridis")]
        assert (
            renderer["extra_arguments"]
            == bridge["extra_arguments"]
            == [{"use_intra_process_comms": True}]
        )
    assert bridge["package"] == "kinect2_bridge"
    assert bridge["plugin"] == "kinect2_bridge::Kinect2BridgeComponent"
    assert bridge["namespace"] == "oasis"
    assert bridge["name"] == "kinect2_bridge_hallway"
    settings: dict[str, str | int] = bridge["parameters"][0]
    assert settings["publish_viridis"] is True
    assert settings["base_name"] == "hallway"
    assert settings["calib_path"] == "/bridge/data"
    assert settings["depth_method"] == settings["reg_method"] == method
    assert settings.get("depth_device") == settings.get("reg_device") == device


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
