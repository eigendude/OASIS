################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Host GPU busy samples. Unknown readings never imply an idle GPU."""

from __future__ import annotations

import ctypes as ct
import json
import os
import plistlib
import subprocess
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Sample:
    """One observation, with the original counters for interval measurements."""

    # Driver API and counter semantics
    source: str
    # Busiest device or hardware queue, 0 to 100 percent
    percent: float
    # Native readings keyed by engine or device, units in the key
    raw: dict[str, int | float]


Reader = Callable[[], Sample | None]


def percentages(source: str, values: dict[str, float]) -> Sample | None:
    if not values or not all(0 <= value <= 100 for value in values.values()):
        return None
    return Sample(
        source, max(values.values()), {f"{k}_pct": v for k, v in values.items()}
    )


def v3d_counters(path: Path) -> dict[str, int]:
    """Read one coherent V3D snapshot, excluding CPU and cache housekeeping."""
    rows: list[str] = path.read_text().splitlines()
    if not rows or rows[0].split() != ["queue", "timestamp", "jobs", "runtime"]:
        raise ValueError("Unknown V3D counters")
    counters: dict[str, int] = {}
    for row in rows[1:]:
        queue, stamp, _, runtime = row.split()
        if queue in ("render", "bin", "csd", "tfu"):
            if counters.setdefault("stamp_ns", int(stamp)) != int(stamp):
                raise ValueError("Mixed V3D timestamps")
            counters[queue] = int(runtime)
    if "render" not in counters:
        raise ValueError("Missing V3D render queue")
    return counters


class BusyTime:
    """Difference cumulative busy nanoseconds against their own sample clock."""

    def __init__(self, source: str, counters: Callable[[], dict[str, int]]) -> None:
        self.source: str = source
        self.counters: Callable[[], dict[str, int]] = counters
        self.previous: dict[str, int] = {}

    def __call__(self) -> Sample | None:
        previous: dict[str, int] = self.previous
        self.previous = {}
        current: dict[str, int] = self.counters()
        if (
            "stamp_ns" not in current
            or len(current) < 2
            or any(type(v) is not int or v < 0 for v in current.values())
        ):
            return None
        self.previous = current
        if current.keys() != previous.keys():
            return None
        elapsed: int = current["stamp_ns"] - previous["stamp_ns"]
        if elapsed <= 0:
            return None
        deltas: list[int] = [
            current[k] - previous[k] for k in current if k != "stamp_ns"
        ]
        if min(deltas) < 0:
            return None
        # Queues may overlap. Runtime accounting can cross a sample boundary,
        # so bound the display and preserve both unmodified counter snapshots.
        raw: dict[str, int | float] = {
            "start_ns": previous["stamp_ns"],
            "end_ns": current["stamp_ns"],
        }
        for name in current:
            if name != "stamp_ns":
                raw[name + "_start_ns"] = previous[name]
                raw[name + "_end_ns"] = current[name]
        return Sample(self.source, min(100.0, 100.0 * max(deltas) / elapsed), raw)


def intel_counters() -> dict[str, int]:
    path: Path = Path("/run/oasis-i915/busy.json")
    values: dict[str, int] = json.loads(path.read_bytes())
    # The helper updates twice per second on the same monotonic clock
    if not 0 <= time.monotonic_ns() - values["stamp_ns"] < 2_000_000_000:
        raise ValueError("Expired Intel counters")
    return values


def apple() -> Sample | None:
    data: bytes = subprocess.check_output(
        ["/usr/sbin/ioreg", "-a", "-r", "-c", "IOAccelerator", "-d", "1"], timeout=0.5
    )
    devices: list[dict[str, Any]] = plistlib.loads(data)
    values: dict[str, float] = {}
    for index, device in enumerate(devices):
        busy: Any = device.get("PerformanceStatistics", {}).get("Device Utilization %")
        if busy is not None:
            values[str(index)] = float(busy)
    return percentages("IOAccelerator", values)


def nvidia() -> Sample | None:
    """Use GPU engine load, not memory-controller load."""
    lib: ct.CDLL = ct.CDLL("libnvidia-ml.so.1")
    if lib.nvmlInit_v2():
        return None
    try:
        count: ct.c_uint = ct.c_uint()
        if lib.nvmlDeviceGetCount_v2(ct.byref(count)):
            return None
        readings: dict[str, float] = {}
        for index in range(count.value):
            handle: ct.c_void_p = ct.c_void_p()
            # nvmlUtilization_t contains GPU and memory percentages, in order
            rates: Any = (ct.c_uint * 2)()
            if lib.nvmlDeviceGetHandleByIndex_v2(
                index, ct.byref(handle)
            ) or lib.nvmlDeviceGetUtilizationRates(handle, ct.byref(rates)):
                return None
            readings[str(index)] = float(rates[0])
        return percentages("NVML", readings)
    finally:
        lib.nvmlShutdown()


class Radeon:
    """Sample the read-only R600 GUI_ACTIVE bit through the kernel DRM API."""

    def __init__(self, path: Path) -> None:
        self.lib: ct.CDLL = ct.CDLL("libdrm.so.2")
        self.fd: int = os.open(path, os.O_RDWR)
        self.busy: int = 0
        self.count: int = 0

    def tick(self) -> None:
        # GRBM_STATUS byte offset, RADEON_INFO_READ_REG and DRM_RADEON_INFO
        value: ct.c_uint32 = ct.c_uint32(0x8010)
        query: Any = (ct.c_uint64 * 2)(0x24, ct.addressof(value))
        if self.lib.drmCommandWriteRead(self.fd, 0x27, query, ct.sizeof(query)):
            raise OSError("GRBM_STATUS unavailable")
        # Bit 31 is GUI_ACTIVE
        self.busy += value.value >> 31
        self.count += 1

    def __call__(self) -> Sample | None:
        busy, count = self.busy, self.count
        self.busy = self.count = 0
        if not count:
            return None
        return Sample(
            "radeon-GUI_ACTIVE",
            100.0 * busy / count,
            {"busy_ticks": busy, "ticks": count},
        )

    def close(self) -> None:
        os.close(self.fd)


def detect(drm: Path = Path("/sys/class/drm")) -> Reader | None:
    if sys.platform == "darwin":
        return apple
    for device in sorted(drm.glob("renderD*/device")):
        driver: str = (device / "driver").resolve().name
        if driver == "v3d":
            return BusyTime("v3d", lambda: v3d_counters(device / "gpu_stats"))
        if driver == "i915":
            return BusyTime("i915", intel_counters)
        if driver == "nvidia":
            return nvidia
        if driver == "radeon":
            return Radeon(Path("/dev/dri") / device.parent.name)
        path: Path = device / "gpu_busy_percent"
        if path.exists():
            return lambda: percentages(driver, {"gpu": float(path.read_text())})
    return None
