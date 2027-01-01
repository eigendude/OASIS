# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bind the native detector to the same reviewed T0 artifact as Panel."""

import hashlib
import json
import sys
from pathlib import Path
from typing import Any
from typing import TextIO


def emit_strip(spec: dict[str, Any], f: TextIO) -> None:
    """Pin the photometric conversion and aperture used for the reference exposures."""
    conversion: str = spec.get("native_color", "station-8bit")
    if conversion not in ("station-8bit", "opencv-ycrcb-full"):
        raise ValueError("Invalid Station native color conversion")
    use_cv: str = str(conversion == "opencv-ycrcb-full").lower()
    print(f"constexpr bool calibrated_ycrcb = {use_cv};", file=f)
    rows: list[int] = spec.get("stripe_window_rows", [280] * 640)
    if (
        not isinstance(rows, list)
        or len(rows) != 640
        or any(type(i) is not int or i not in (277, 280) for i in rows)
    ):
        raise ValueError("Invalid Station stripe windows")
    values_rows: str = ", ".join(map(str, rows))
    print(f"constexpr int stripe_window_rows[] = {{{values_rows}}};", file=f)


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
    shift: int = spec.get("panel_shift_px", 0)
    if type(shift) is not int or not 0 <= 240 + shift <= 480 - 130:
        raise ValueError("Clipped Station colour strip")
    print(f"constexpr int panel_shift_px = {shift};", file=f)
    track_y: float = float(spec.get("track_y_mm", 180.0))
    if track_y not in (168.0, 180.0):
        raise ValueError("Unknown Station straight")
    print(f"constexpr double track_y_mm = {track_y};", file=f)
    emit_strip(spec, f)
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
