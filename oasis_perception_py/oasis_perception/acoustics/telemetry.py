################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Join acoustic windows to measured signals with explicit freshness limits."""

from __future__ import annotations

import json
import math
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path
from typing import Any

from oasis_perception.acoustics.recording import NS


# At 15 Hz allow about 1.5 exposure periods, never fill a long blind interval
FRESH: int = NS // 10
Row = dict[str, Any]


class Telemetry:
    def __init__(self, path: Path) -> None:
        self.data: dict[str, dict[int, Row]] = defaultdict(dict)
        self.buttons: list[tuple[int, str]] = []
        previous: dict[str, bool] = {}
        if path.is_file():
            with path.open() as stream:
                for line in stream:
                    item: Row = json.loads(line)
                    topic: str = item["topic"]
                    name: str = topic.rsplit("/", 1)[-1]
                    if name == "v3":
                        name = topic.removesuffix("/v3").rsplit("/", 1)[-1]
                    elif name in ("power_meter_0", "power_meter_1"):
                        # Older reports have different current units.
                        continue
                    msg: Row = item["message"]
                    header: Row = msg.get("header", {}).get("stamp", {})
                    t: int = (
                        (header.get("sec", 0) * NS + header.get("nanosec", 0))
                        or item.get("source_ns")
                        or item["received_ns"]
                    )
                    if name == "boxcar_motion":
                        msg = json.loads(msg["data"])
                        self.data["camera"][msg["stamp_ns"]] = msg
                    elif name in (
                        "power_meter_0",
                        "power_meter_1",
                        "traction_status",
                        "traction_voltage",
                    ):
                        self.data[name][t] = msg
                    elif name == "input":
                        self.data[name][t] = msg
                        for button in msg.get("digital_buttons", []):
                            key: str = button["name"]
                            value: bool = bool(button["pressed"])
                            if key in previous and previous[key] != value:
                                self.buttons.append(
                                    (t, key + (" down" if value else " up"))
                                )
                            previous[key] = value
        self.times: dict[str, list[int]] = {k: sorted(v) for k, v in self.data.items()}
        self.buttons.sort()

    def nearest(self, kind: str, stamp: int) -> tuple[int | None, Row]:
        times: list[int] = self.times.get(kind, [])
        index: int = bisect_left(times, stamp)
        stamp_at: int = min(
            times[max(0, index - 1) : index + 1],
            key=lambda t: abs(t - stamp),
            default=0,
        )
        if stamp_at and abs(stamp_at - stamp) <= FRESH:
            return stamp_at, self.data[kind][stamp_at]
        return None, {}

    def at(self, stamp: int) -> Row:
        row: Row = {}
        row["voltage_ns"], voltage = self.nearest("traction_voltage", stamp)
        row["status_ns"], status = self.nearest("traction_status", stamp)
        row["duty"] = status.get("duty_cycle")
        row["volts"] = voltage.get("data")
        if status.get("feedback_fresh") and row["volts"] is None:
            row["voltage_ns"] = row["status_ns"]
            row["volts"] = status["measured_voltage"]
        for i, label in enumerate(("station", "far")):
            row[label + "_ns"], meter = self.nearest(f"power_meter_{i}", stamp)
            row[label + "_ma"] = (
                meter["current"] * 1000
                if meter.get("contract") == 3
                and meter.get("epoch_ns", 0) > 0
                and meter.get("status") == 0
                and meter.get("words_present")
                and meter.get("filtered") is True
                and 0 <= meter.get("voltage_current_word", -1) < 2**31
                and not meter.get("fault_word", 2) & 2
                and not meter.get("overcurrent", True)
                and 0 <= meter.get("current", -1) < math.inf
                else None
            )
        row["input_ns"], _ = self.nearest("input", stamp)
        row["camera_ns"], _ = self.nearest("camera", stamp)
        times: list[int] = self.times.get("camera", [])
        j: int = bisect_left(times, stamp)
        row["speed_mm_s"] = None
        if 0 < j < len(times):
            left, right = times[j - 1 : j + 1]
            a, b = (self.data["camera"][t].get("mm") for t in (left, right))
            if right - left <= FRESH and a is not None and b is not None:
                row["speed_mm_s"] = abs(b - a) * NS / (right - left)
        for key, value in row.items():
            if value is not None and (
                not isinstance(value, (int, float)) or not math.isfinite(value)
            ):
                row[key] = None
        row["irms"] = "ACS37800-IRMS-uQ16/3"
        return row


class Environment:
    """Carry prior air readings only through their declared validity."""

    def __init__(self, folder: Path) -> None:
        self.data: dict[str, dict[int, Row]] = defaultdict(dict)
        for path in sorted(folder.glob("air-*.jsonl")):
            with path.open() as stream:
                for line in stream:
                    row: Row = json.loads(line)
                    self.data[row["key"]][row["stamp_ns"]] = row
        self.times: dict[str, list[int]] = {
            key: sorted(series) for key, series in self.data.items()
        }

    def at(self, stamp: int) -> Row:
        result: Row = {}
        for key, times in self.times.items():
            i: int = bisect_left(times, stamp + 1) - 1
            reading: Row = self.data[key][times[i]] if i >= 0 else {}
            value: Any = reading.get("value")
            prefix: str = "air_" + key
            source: int | None = reading.get("stamp_ns")
            result[prefix + "_ns"] = source
            result[prefix + "_unit"] = reading.get("unit")
            result[prefix] = (
                value
                if (
                    source is not None
                    and stamp - source <= NS * reading.get("ttl_s", 0)
                    and reading.get("valid", True)
                    and isinstance(value, (float, int))
                    and math.isfinite(value)
                )
                else None
            )
        return result
