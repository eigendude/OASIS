################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optional NVIDIA tachometers, separate from percentage fan targets."""

from __future__ import annotations

import ctypes as ct
from typing import Any


def readings(lib: Any) -> dict[str, float]:
    result: dict[str, float] = {}
    if lib.nvmlInit_v2():
        return result
    try:
        count: ct.c_uint = ct.c_uint()
        if lib.nvmlDeviceGetCount_v2(ct.byref(count)):
            return result
        for gpu in range(count.value):
            device: ct.c_void_p = ct.c_void_p()
            fans: ct.c_uint = ct.c_uint()
            if lib.nvmlDeviceGetHandleByIndex_v2(
                gpu, ct.byref(device)
            ) or lib.nvmlDeviceGetNumFans(device, ct.byref(fans)):
                continue
            for index in range(fans.value):
                # nvmlFanSpeedInfo_v1_t has a versioned size, index and RPM
                fields: Any = ct.c_uint * 3
                info: Any = fields((1 << 24) + ct.sizeof(fields), index, 0)
                if lib.nvmlDeviceGetFanSpeedRPM(device, ct.byref(info)) == 0:
                    result[f"NVML/gpu{gpu}/fan{index}"] = float(info[2])
    finally:
        lib.nvmlShutdown()
    return result


def gpu_fans() -> dict[str, float]:
    try:
        return readings(ct.CDLL("libnvidia-ml.so.1"))
    except (OSError, AttributeError):
        return {}
