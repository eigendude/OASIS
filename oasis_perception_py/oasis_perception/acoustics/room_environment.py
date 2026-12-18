################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Join environmental evidence without using sound to select door states."""

from __future__ import annotations

import json
from pathlib import Path
from statistics import median

from oasis_perception.acoustics import air
from oasis_perception.acoustics.conditions import comparable
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.telemetry import Row


def align(
    folder: Path,
    run: Row,
    labels: list[Row],
    sensors: dict[str, Row],
    data: dict[str, list[Row]],
    estimates: Row,
) -> None:
    zero: int = int(run["zero"])
    end: int = zero + round(run["duration"] * NS)
    start: int = zero - air.MARGIN
    finish: int = end + air.MARGIN
    channels: Row = air.history(data, sensors, start, finish)

    def sec(t: int) -> float:
        return round((t - zero) / NS, 5)

    observed: list[Row] = [
        r for r in labels if r["start_ns"] < finish and r["end_ns"] > start
    ]
    bins: dict[int, str] = estimates["predictions"]
    predictions: list[list] = [
        [t, t + air.STEP, bins[t]] for t in sorted(bins) if start <= t < finish
    ]
    details: Row = {
        "start_ns": start,
        "end_ns": finish,
        "channels": channels,
        "observations": observed,
        "air_only": predictions,
        "validation": estimates["folds"],
    }
    dest: Path = folder / "environment.json"
    tmp: Path = dest.with_suffix(".tmp")
    tmp.write_text(json.dumps(details, allow_nan=False))
    tmp.replace(dest)
    boundaries: set[int] = {zero, end}
    for label in observed:
        boundaries.update(
            t
            for key, t in label.items()
            if key in ("start_ns", "opened_ns", "closed_ns", "end_ns")
            and zero < t < end
        )
    boundaries.update(
        t for t in range((zero // air.STEP + 1) * air.STEP, end, air.STEP)
    )
    edges: list[int] = sorted(boundaries)
    run["door"] = [
        [
            sec(a),
            sec(b),
            air.observed(labels, a, b),
            bins.get(a // air.STEP * air.STEP, air.UNKNOWN),
        ]
        for a, b in zip(edges, edges[1:])
    ]
    run["air"] = {}
    for key, sensor in channels.items():
        rows: list[Row] = [r for r in sensor["rows"] if air.usable(r, sensor)]
        run["air"][key] = {
            "sensor": sensor["sensor"],
            "unit": sensor["unit"],
            "location": sensor["location"],
            "ttl": sensor["ttl_s"],
            "gaps": [[sec(a), sec(b)] for a, b in sensor["gaps_ns"]],
            "values": [[sec(r["stamp_ns"]), round(r["value"], 4)] for r in rows],
        }
    for p in [*run["passes"], run["early"], run["loaded"]]:
        if p:
            for clip in (p, p["background"]):
                if clip:
                    t: int = zero + round(clip["t"] * NS)
                    clip["inferred"] = bins.get(t // air.STEP * air.STEP, air.UNKNOWN)


def door_pairs(runs: list[Row]) -> list[Row]:
    candidates: list[tuple[int, Row, Row]] = []
    for run in runs:
        for clip in run.pop("parked"):
            if clip["stable"]:
                candidates.append((int(run["zero"]) + round(clip["t"] * NS), clip, run))
    closed: list[tuple[int, Row, Row]] = [
        x for x in candidates if x[1]["observed"] == "closed"
    ]
    result: list[Row] = []
    # Disjoint controls, paired by proximity without looking at sound
    for stamp, a, run in sorted(candidates, key=lambda x: x[0]):
        if a["observed"] != "open":
            continue
        possible: list[tuple[int, Row, Row]] = [
            x
            for x in closed
            if abs(x[0] - stamp) <= 180 * NS
            and comparable(a["context"], x[1]["context"])
        ]
        if possible:
            chosen: tuple[int, Row, Row] = min(
                possible, key=lambda x: abs(x[0] - stamp)
            )
            closed.remove(chosen)
            result.append(
                {
                    "open": {**a, "session": run["id"]},
                    "closed": {**chosen[1], "session": chosen[2]["id"]},
                }
            )
    return result


def motor_stats(passes: list[Row]) -> list[Row]:
    result: list[Row] = []
    for motor in sorted({p["motor"] for p in passes if p["motor"]}):
        all_passes: list[Row] = [p for p in passes if p["motor"] == motor]
        for strict in (True, False):
            group: list[Row] = [
                p
                for p in all_passes
                if p["background"] and (not strict or p["matched"])
            ]
            row: Row = {
                "motor": motor,
                "controlled": strict,
                "count": len(group),
                "total": len(all_passes),
            }
            for key in ("rms", "whine"):
                row[key] = (
                    round(median(p[key] - p["background"][key] for p in group), 2)
                    if group
                    else None
                )
            result.append(row)
    return result
