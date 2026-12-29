# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bind the native detector to the same reviewed T0 artifact as Panel."""

import hashlib
import json
import sys
from pathlib import Path
from typing import Any

raw: bytes = Path(sys.argv[1]).read_bytes()
digest: str = hashlib.sha256(raw).hexdigest()
if digest != "1b3de3274a7213a18c7c600af73e1a53e9ffd1eff0831cc140261bdb16f73512":
    raise ValueError("Review new Station registration before use")
spec: dict[str, Any] = json.loads(raw)


def flatten(data: Any) -> list[float]:
    if isinstance(data, list):
        return [v for row in data for v in flatten(row)]
    return [float(data)]


with Path(sys.argv[2]).open("w") as f:
    print(f'constexpr char registration[] = "{digest}";', file=f)
    for key in (
        "K",
        "D",
        "grid_px",
        "camera_from_T0_mm",
        "observed_span_m",
        "edge_to_contact_mm",
        "placement_estimate_m",
    ):
        values: str = ", ".join(map(str, flatten(spec[key])))
        print(f"constexpr double {key}[] = {{{values}}};", file=f)
