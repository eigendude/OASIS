# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station IMX219 source modes and common optical frame identities."""

# Full-array sampling, with 2x2 binning at the highest supported cadence
FULL: str = "3280:2464"
BINNED: str = "1640:1232"
BINNED_FRAME: str = "station_imx219_1640x1232_optical_frame"
MODES: dict[int, str] = {15: FULL, 20: FULL, 30: BINNED}
DEFAULT_FPS: int = 15

# Keep the 15 Hz budget and bound all-intra decoding and network traffic.
VIDEO_BITRATE: dict[int, int] = {15: 6_000_000, 20: 8_000_000, 30: 8_000_000}


def fixed_fps(limits: list[int], mode: str) -> int:
    """Resolve fixed frame-duration controls (microseconds) without rounding aliases."""
    for fps, sensor in MODES.items():
        if mode == sensor and limits == [round(1_000_000 / fps)] * 2:
            return fps
    raise ValueError("Unsupported Station mode or frame duration")
