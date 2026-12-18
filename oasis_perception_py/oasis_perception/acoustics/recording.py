################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Map immutable native PCM to the Station exposure clock."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from oasis_perception.acoustics.lossless import read


RATE: int = 48000
NS: int = 1_000_000_000
# A persistent 10 ms clock step is half a nominal audio packet
STEP: int = NS // 100


@dataclass(frozen=True)
class Segment:
    """Contiguous native samples, frame offset and robust Unix ns anchors."""

    samples: np.ndarray
    first: int
    origin: int
    frames: np.ndarray
    offsets: np.ndarray

    def stamp(self, frame: int) -> int:
        return self.origin + round(
            frame * NS / RATE + float(np.interp(frame, self.frames, self.offsets))
        )

    def mix(self, output: np.ndarray, zero: int) -> None:
        """Apply clock drift correction only to the listening copy."""
        left: int = max(0, round((self.stamp(0) - zero) * RATE / NS))
        right: int = min(
            len(output), round((self.stamp(len(self.samples)) - zero) * RATE / NS)
        )
        if left >= right:
            return
        native: np.ndarray = np.arange(len(self.samples))
        # Work relative to the chapter origin to preserve ns precision
        ticks: np.ndarray = (
            self.frames + (self.origin - zero + self.offsets) * RATE / NS
        )
        source: np.ndarray = np.interp(np.arange(left, right), ticks, self.frames)
        output[left:right] = np.rint(np.interp(source, native, self.samples)).astype(
            "<i2"
        )


def load(session: Path) -> list[Segment]:
    path: Path = session / "microphone"
    meta: dict[str, Any] = json.loads((path / "audio.json").read_text())
    if (meta["rate"], meta["format"], meta["channels"]) != (RATE, "S16_LE", 1):
        raise ValueError("Unexpected PCM format")
    samples: np.ndarray = np.frombuffer(read(path), dtype="<i2")
    starts: list[int] = []
    offsets: list[int] = []
    end: int = 0
    with (path / "audio.jsonl").open() as index:
        for line in index:
            row: dict[str, int] = json.loads(line)
            if row["first"] != end or row["frames"] <= 0 or row["stamp_ns"] <= 0:
                raise ValueError("Noncontiguous native PCM index")
            starts.append(end)
            offsets.append(row["stamp_ns"] - round(end * NS / RATE))
            end += row["frames"]
    if not end or end != len(samples) or end != meta["frames"]:
        raise ValueError("Incomplete PCM archive")
    # Reject isolated scheduler outliers before splitting at wall-clock steps
    residual: np.ndarray = np.array(offsets, dtype=np.int64) - offsets[0]
    padded: np.ndarray = np.pad(residual, 2, mode="edge")
    smooth: np.ndarray = np.median(
        np.lib.stride_tricks.sliding_window_view(padded, 5), axis=1
    )
    boundaries: list[int] = [
        0,
        *(np.flatnonzero(np.abs(np.diff(smooth)) > STEP) + 1).tolist(),
        len(starts),
    ]
    starts.append(end)
    result: list[Segment] = []
    for a, b in zip(boundaries, boundaries[1:]):
        first, last = starts[a], starts[b]
        positions: np.ndarray = np.array(starts[a:b]) - first
        # One median timing anchor per native second. Never bridge a clock step
        groups: np.ndarray = positions // RATE
        points: list[float] = []
        drift: list[float] = []
        for group in np.unique(groups):
            points.append(float(np.median(positions[groups == group])))
            drift.append(float(np.median(residual[a:b][groups == group])))
        segment: Segment = Segment(
            samples[first:last],
            first,
            offsets[0] + round(first * NS / RATE),
            np.array([0, *points, last - first]),
            np.array([drift[0], *drift, drift[-1]]),
        )
        if result and segment.stamp(0) < result[-1].stamp(len(result[-1].samples)):
            raise ValueError("Ambiguous backwards audio clock step")
        result.append(segment)
    return result
