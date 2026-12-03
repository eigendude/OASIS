################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path


def intel_gpu_index(report: str) -> int | None:
    """Return the SDK's flat device index for an available Intel OpenCL GPU"""

    # Both Kinect backends enumerate every device in platform order
    devices: dict[str, dict[str, str]] = {}
    for key, prop, value in re.findall(
        r"^\[([^\]/]+/\d+)\][ \t]+(CL_DEVICE_(?:VENDOR_ID|TYPE|AVAILABLE|COMPILER_AVAILABLE))"
        r"[ \t]+(.+)$",
        report,
        flags=re.MULTILINE,
    ):
        devices.setdefault(key, {})[prop] = value.strip()
    for index, properties in enumerate(devices.values()):
        if (
            properties.get("CL_DEVICE_VENDOR_ID", "").lower() == "0x8086"
            and "CL_DEVICE_TYPE_GPU" in properties.get("CL_DEVICE_TYPE", "")
            and properties.get("CL_DEVICE_AVAILABLE") == "CL_TRUE"
            and properties.get("CL_DEVICE_COMPILER_AVAILABLE") == "CL_TRUE"
        ):
            return index
    return None


def kinect_opencl_device() -> int | None:
    """Check the installed SDK and the devices visible to the launch user"""

    if sys.platform != "linux":
        return None
    for prefix in filter(
        None, os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
    ):
        header: Path = Path(prefix) / "include/libfreenect2/config.h"
        if header.is_file():
            break
    else:
        return None
    try:
        if (
            "#define LIBFREENECT2_WITH_OPENCL_SUPPORT"
            not in header.read_text().splitlines()
        ):
            return None
        report: str = subprocess.check_output(
            ["clinfo", "--raw"], text=True, stderr=subprocess.DEVNULL, timeout=5
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return intel_gpu_index(report)
