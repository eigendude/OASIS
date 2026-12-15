################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Descriptive spectral evidence only. Never import this module into a driver."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.spectrum import FREQ
from oasis_perception.acoustics.spectrum import OTHER
from oasis_perception.acoustics.spectrum import PWM
from oasis_perception.acoustics.spectrum import SIZE
from oasis_perception.acoustics.telemetry import Row


# Avoid the Hann main lobe and look for matched sidebands out to 250 Hz
OFFSETS: np.ndarray = np.arange(4, 33)
# Require peaks to clear the measured idle 95th percentile by 6 dB
MARGIN: float = 6
# Nonoverlapping FFT intervals for the descriptive partial correlations
WINDOW_NS: int = round(SIZE * NS / RATE)


def write_rows(path: Path, rows: list[Row]) -> None:
    if not rows:
        return
    with path.open("w", newline="") as stream:
        writer: csv.DictWriter[str] = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def spectral_evidence(
    rows: list[Row], matrix: np.ndarray, idle: np.ndarray, output: Path
) -> list[Row]:
    if (
        idle.ndim != 2
        or idle.shape[1] != len(FREQ)
        or len(idle) < 10
        or not np.all(np.isfinite(idle))
    ):
        raise ValueError("Expected full-resolution independent idle spectra")
    low, median, upper = np.percentile(idle, [5, 50, 95], axis=0)
    np.savetxt(
        output / "idle-range.csv",
        np.column_stack([FREQ, low, median, upper]),
        delimiter=",",
        header="hz,p05_dbfs,median_dbfs,p95_dbfs",
        comments="",
        fmt="%.4f",
    )
    centers: list[int] = [round(n * PWM * SIZE / RATE) for n in range(1, 7)]
    floor: dict[int, float] = {
        k: float(np.percentile(idle[:, k - 1 : k + 2].max(axis=1), 95)) for k in centers
    }
    tracks: list[Row] = []
    last: dict[int, int] = {}
    count: int = 0
    previous: int = 0
    for row, s in zip(rows, matrix):
        if row["stamp_ns"] - previous > WINDOW_NS // 2:
            last.clear()
        previous = row["stamp_ns"]
        excess: np.ndarray = s - upper
        peaks: np.ndarray = (
            (s > np.roll(s, 1)) & (s >= np.roll(s, -1)) & (excess >= MARGIN)
        )
        peaks[[0, -1]] = False
        for n in range(1, 7):
            center: int = round(n * PWM * SIZE / RATE)
            left, right = center - OFFSETS, center + OFFSETS
            pair: np.ndarray = np.where(
                peaks[left] & peaks[right],
                np.minimum(excess[left], excess[right]),
                -np.inf,
            )
            peak: int = int(np.argmax(pair))
            # Compare the same peak statistic across identical three-bin bands
            row[f"h{n}_over_idle_db"] = float(row[f"pwm{n}_dbfs"] - floor[center])
            side: bool = bool(
                np.isfinite(pair[peak]) and row[f"h{n}_over_idle_db"] >= MARGIN
            )
            row[f"h{n}_side_hz"] = float(FREQ[OFFSETS[peak]]) if side else None
            row[f"h{n}_left_dbfs"] = float(s[left[peak]]) if side else None
            row[f"h{n}_right_dbfs"] = float(s[right[peak]]) if side else None
            if side:
                # Exclude every detected symmetric pair from the rotation candidates
                valid = np.isfinite(pair)
                peaks[left[valid]] = False
                peaks[right[valid]] = False
        candidates: np.ndarray = np.flatnonzero(peaks & OTHER)
        # Track at most three non-PWM peaks, matching within 3 bins per hop
        current: dict[int, int] = {}
        for k in candidates[np.argsort(-excess[candidates])[:3]]:
            nearest: int = min(last, key=lambda j: abs(j - int(k)), default=-100)
            if abs(nearest - k) <= 3:
                identity: int = last.pop(nearest)
            else:
                count += 1
                identity = count
            current[int(k)] = identity
            tracks.append(
                {
                    "stamp_ns": row["stamp_ns"],
                    "track": identity,
                    "hz": float(FREQ[k]),
                    "dbfs": float(s[k]),
                    "above_idle_p95_db": float(excess[k]),
                }
            )
        last = current
        best: int | None = next(iter(current), None)
        row["independent_hz"] = float(FREQ[best]) if best is not None else None
        row["track"] = current.get(best) if best is not None else None
    write_rows(output / "peaks.csv", tracks)
    return tracks


def partial(
    rows: list[Row], key: str, position: bool = False, target: str = "speed_mm_s"
) -> Row:
    """Residualize both variables on voltage and optionally panel X."""
    points: list[list[float]] = []
    last: int = 0
    for row in rows:
        if not row["energized"] or row["clipped"] or row["stamp_ns"] - last < WINDOW_NS:
            continue
        if any(row[k] is None for k in ("volts", target, "x_mm", key)):
            continue
        points.append([row[key], row[target], abs(row["volts"]), row["x_mm"]])
        last = row["stamp_ns"]
    result: Row = {
        "feature": key,
        "target": target,
        "controls": "|V| and position" if position else "|V|",
        "windows": len(points),
        "partial_r": None,
        "reason": "fewer than eight windows",
    }
    if len(points) < 8:
        return result
    data: np.ndarray = np.asarray(points)
    controls: np.ndarray = data[:, 2 : 4 if position else 3]
    design: np.ndarray = np.column_stack(
        (np.ones(len(points)), controls - controls.mean(axis=0))
    )
    residuals: np.ndarray = (
        data[:, :2] - design @ np.linalg.lstsq(design, data[:, :2], rcond=None)[0]
    )
    if (
        np.ptp(data[:, 1]) < 10
        or residuals[:, 1].std() < 2
        or residuals[:, 0].std() < 1e-6
    ):
        result["reason"] = "insufficient independent variation"
        return result
    result.update(partial_r=float(np.corrcoef(residuals.T)[0, 1]), reason="")
    return result


def relationships(rows: list[Row], tracks: list[Row]) -> list[Row]:
    results: list[Row] = []
    fields: list[str] = [
        "rms_dbfs",
        "high_dbfs",
        "dominant_hz",
        *(f"h{n}_side_hz" for n in range(1, 7)),
        *(f"pwm{n}_dbfs" for n in range(1, 7)),
    ]
    for edge in sorted({r["landmark"] for r in rows}):
        subset: list[Row] = [r for r in rows if r["landmark"] == edge]
        by_stamp: dict[int, Row] = {r["stamp_ns"]: r for r in subset}
        groups: dict[int, list[Row]] = {}
        for peak in tracks:
            sample = by_stamp.get(peak["stamp_ns"])
            if sample is not None:
                groups.setdefault(peak["track"], []).append(
                    {**sample, "independent_hz": peak["hz"]}
                )
        for target in ("speed_mm_s", "velocity_mm_s"):
            for position in (False, True):
                for key in fields:
                    results.append(
                        {
                            "landmark": edge,
                            "track": None,
                            **partial(subset, key, position, target),
                        }
                    )
                for track, same in groups.items():
                    if len(same) >= 8:
                        results.append(
                            {
                                "landmark": edge,
                                "track": track,
                                **partial(same, "independent_hz", position, target),
                            }
                        )
    return results
