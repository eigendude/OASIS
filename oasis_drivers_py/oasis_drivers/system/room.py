################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read physical tachometers. A missing reading is distinct from zero RPM."""

from __future__ import annotations

import json
import math
import re
from collections.abc import Callable
from pathlib import Path
from typing import Any

from oasis_drivers.system.asus_f3ka import sample
from oasis_drivers.system.nvidia_fans import gpu_fans


def linux_fans(clock_ns: Callable[[], int]) -> dict[str, float]:
    """Combine hwmon, an optional board-specific reader and NVML."""
    return {**tachometers(), **sample(clock_ns), **gpu_fans()}


def tachometers(root: Path = Path("/sys/class/hwmon")) -> dict[str, float]:
    values: dict[str, float] = {}
    for path in sorted(root.glob("hwmon*/fan*_input")):
        try:
            chip: str = (path.parent / "name").read_text().strip()
            label: Path = path.with_name(path.name.replace("_input", "_label"))
            try:
                name: str = label.read_text().strip()
            except OSError:
                # Some Dell firmware exposes a label that returns EINVAL
                name = ""
            key: str = "/".join(
                filter(None, [chip, path.parent.name, path.name.split("_")[0], name])
            )
            value: float = float(path.read_text())
            if math.isfinite(value) and value >= 0:
                values[key] = value
        except (ValueError, OSError):
            continue
    return values


def load_references(path: Path, host: str) -> dict[str, dict[str, Any]]:
    """Load host-specific reference RPM with source and recording ID."""
    result: dict[str, dict[str, Any]] = {}
    try:
        rows: Any = json.loads(path.read_text())
    except (OSError, ValueError):
        return result
    if not isinstance(rows, dict):
        return result
    prefix: str = f"rpm/{host}/"
    key: str
    row: Any
    for key, row in rows.items():
        if not key.startswith(prefix) or not isinstance(row, dict):
            continue
        limit: Any = row.get("rpm")
        if (
            type(limit) in (int, float)
            and 0 < limit < 100000
            and isinstance(row.get("source"), str)
            and isinstance(row.get("recording"), str)
        ):
            result[key[len(prefix) :]] = {
                "rpm": limit,
                "source": row["source"],
                "recording": row["recording"],
            }
    return result


def speed_metadata(
    readings: dict[str, float], references: dict[str, dict[str, Any]]
) -> dict[str, Any]:
    """Report observed percent of a reference, omitting unknown denominators."""
    pct: dict[str, float] = {}
    refs: dict[str, dict[str, Any]] = {}
    key: str
    value: float
    for key, value in readings.items():
        # Kernel hwmon numbers can change after a reboot
        stable: str = re.sub(r"/hwmon[0-9]+/", "/", key)
        if stable in references:
            refs[key] = references[stable]
            # Keep overspeed visible when nominal and actual RPM differ
            pct[key] = round(100 * value / refs[key]["rpm"], 2)
    return {"rpm_pct": pct, "rpm_references": refs}
