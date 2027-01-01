################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Read only Intel render and compute PMU events, isolated from ROS."""

import ctypes as ct
import json
import os
import struct
import time
from pathlib import Path


def open_counter(event: Path) -> int:
    if Path(str(event) + ".unit").read_text().strip() != "ns":
        raise ValueError("Expected nanosecond busy counter")
    pmu: Path = event.parent.parent
    kind: int = int((pmu / "type").read_text())
    cpu: int = int((pmu / "cpumask").read_text().split(",")[0].split("-")[0])
    config: int = int(event.read_text().strip().removeprefix("config="), 0)
    # Linux perf_event_attr version 0, with type, size and event selection
    attr: bytes = struct.pack("=IIQ48x", kind, 64, config)
    # x86-64 perf_event_open for the PMU's CPU, all tasks, no event group
    libc: ct.CDLL = ct.CDLL(None, use_errno=True)
    fd: int = libc.syscall(298, attr, -1, cpu, -1, 0)
    if fd < 0:
        raise OSError(ct.get_errno(), event.name)
    return fd


def main() -> None:
    if os.uname().machine != "x86_64":
        raise RuntimeError("Intel PMU helper requires x86-64")
    pmu: Path = Path("/sys/bus/event_source/devices/i915")
    output: Path = Path("/run/oasis-i915/busy.json")
    engines: dict[str, int] = {
        event.stem.removesuffix("-busy"): open_counter(event)
        for event in (pmu / "events").glob("*-busy")
        if event.name.startswith(("rcs", "ccs"))
    }
    if not engines:
        raise RuntimeError("No Intel render or compute counters")
    staging: Path = output.with_suffix(".tmp")
    while True:
        counters: dict[str, int] = {
            key: struct.unpack("=Q", os.read(fd, 8))[0] for key, fd in engines.items()
        }
        counters["stamp_ns"] = time.monotonic_ns()
        staging.write_text(json.dumps(counters))
        staging.replace(output)
        time.sleep(0.5)


if __name__ == "__main__":
    main()
