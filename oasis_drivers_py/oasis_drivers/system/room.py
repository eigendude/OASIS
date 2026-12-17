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

import math
from collections.abc import Callable
from pathlib import Path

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
