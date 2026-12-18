################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read original Station exports and compare co-observed cues with local motion."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from statistics import mean
from statistics import pstdev
from typing import Any

from oasis_control.measurement.electrical import Meter
from oasis_control.measurement.electrical import Pair
from oasis_control.measurement.electrical import paired
from oasis_control.measurement.replay import records
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Channel
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


# Window length exceeds two nominal exposures, below half a Station pass
SPAN: float = 0.3


@dataclass(frozen=True)
class Exposure:
    ns: int
    callback: int
    rear: float | None
    clear: bool | None


def crossings(frames: list[Exposure]) -> list[int]:
    """Reconstruct registered rear edges in exposure order from a closed clip."""
    pose: Pose = Pose()
    channel: Channel[View] = Channel()
    edges: list[int] = []
    base: int = min((f.ns for f in frames), default=0)
    # A closed recording has no live memory or delivery deadline
    for f in sorted(frames, key=lambda f: f.ns):
        now: float = (f.callback - base) / 1e9
        sample: Sample[View] = Sample(
            (f.ns - base) / 1e9, now, now, View(f.rear, f.clear)
        )
        if channel.accept(sample, now, float("inf")):
            edge: float | None = pose.observe(sample)
            if edge is not None:
                edges.append(base + round(edge * 1e9))
    return edges


def cues(features: Path, frames: list[Exposure]) -> Counter[str]:
    """A descriptive confusion table. Only independently visible windows count."""
    totals: Counter[str] = Counter()
    if not features.exists():
        return totals
    ordered: list[Exposure] = sorted(frames, key=lambda f: f.ns)
    stamps: list[int] = [f.ns for f in ordered]
    with features.open() as stream:
        last: int = 0
        for row in csv.DictReader(stream):
            t: int = int(row["stamp_ns"])
            if (
                t - last < SPAN * 1e9
                or float(row["volts"] or 0) < 1
                or not all(
                    row[k] for k in ("pwm1_above_background_db", "station_ma", "far_ma")
                )
            ):
                continue
            window: list[Exposure] = ordered[
                bisect_left(stamps, t - SPAN * 5e8) : bisect_left(
                    stamps, t + SPAN * 5e8
                )
            ]
            x: list[float] = [
                f.rear for f in window if f.rear is not None and f.clear is False
            ]
            if len(x) != len(window) or len(x) < 4:
                continue
            label: str = (
                "still"
                if max(x) - min(x) <= NOISE_MM
                else "moving" if abs(x[-1] - x[0]) >= 4 * NOISE_MM else ""
            )
            if not label:
                continue
            last = t
            totals[label] += 1
            feed: Feed = Feed(
                float(row["station_ma"]) / 1000, float(row["far_ma"]) / 1000
            )
            # Descriptive challenge to a strong PWM tone as a motion detector
            if float(row["pwm1_above_background_db"]) >= 30:
                totals[label + "_tone"] += 1
            if feed.loaded():
                totals[label + "_load"] += 1
            if max(feed.station, feed.far) >= 0.16:
                totals[label + "_high"] += 1
    return totals


def analyze(path: Path, features: Path, fixture: Path | None = None) -> dict[str, Any]:
    frames: list[Exposure] = []
    meters: tuple[list[Meter], list[Meter]] = ([], [])
    volts: list[tuple[int, float]] = []
    drive: list[tuple[int, int, float]] = []
    board: bool | None = None
    board_ns: int = 0
    rejected: int = 0
    for record in records(path):
        if not record.topic.startswith("/oasis/station/"):
            continue
        k: str = record.topic.split("/")[-1]
        msg: dict[str, Any] = record.message
        t: int = record.source_ns or record.received_ns
        if k == "checkerboard_status":
            board, board_ns = msg["data"], t
        elif k == "boxcar_motion":
            obs: dict[str, Any] = json.loads(msg["data"])
            rear: float | None = obs.get("return_mm")
            if rear is None:
                rear = obs.get("mm")
            frames.append(
                Exposure(
                    obs["stamp_ns"],
                    record.received_ns,
                    rear,
                    board if abs(board_ns - obs["stamp_ns"]) < SPAN * 1e9 else None,
                )
            )
        elif k == "traction_voltage":
            volts.append((t, msg["data"]))
        elif k == "traction_state":
            drive.append((t, int(abs(msg["duty_cycle"]) * 1023), msg["target_voltage"]))
        elif k in ("power_meter_0", "power_meter_1"):
            try:
                meters[int(k[-1])].append(Meter.parse(msg))
            except ValueError:
                rejected += 1
    pairs: list[Pair] = paired(*meters)
    edges: list[int] = crossings(frames)
    laps: list[dict[str, Any]] = []
    for start, end in zip(edges, edges[1:]):
        requests: list[tuple[int, float]] = [
            (p, v) for t, p, v in drive if start <= t < end
        ]
        counts: set[int] = {p for p, v in requests}
        rail: list[float] = [v for t, v in volts if start <= t < end]
        load: list[Pair] = [p for p in pairs if start <= p.station.stamp_ns < end]
        if (
            len(counts) == 1
            and 0 not in counts
            and rail
            and load
            and all(v > 0 for p, v in requests)
        ):
            laps.append(
                {
                    "inferred_pwm": requests[0][0],
                    "request": mean(v for p, v in requests),
                    "measured": mean(rail),
                    "station": mean(p.station.rms_a for p in load),
                    "far": mean(p.far.rms_a for p in load),
                    "seconds": (end - start) / 1e9,
                }
            )
    if fixture:
        with path.open("rb") as stream:
            digest: str = hashlib.file_digest(stream, "sha256").hexdigest()
        first: int = next((t for t, p, v in drive if p), 0)
        # Keep meter pairs only for the short starts. D5 here is inferred
        # from published duty, never a hardware acknowledgment
        powered: list[list[float]] = []
        if not edges:
            for pair in pairs:
                stamp: int = pair.station.stamp_ns
                if first <= stamp <= first + 4e9:
                    count: int = next(
                        (p for t, p, v in reversed(drive) if t <= stamp), 0
                    )
                    if count:
                        powered.append(
                            [
                                stamp,
                                count,
                                next(v for t, v in reversed(volts) if t <= stamp),
                                pair.station.rms_a,
                                pair.far.rms_a,
                            ]
                        )
        # Retain actual exposure sequences bracketing edges, plus short starts
        with fixture.open("x") as out:
            out.write(
                json.dumps(
                    {"source": path.parent.name, "sha256": digest, "powered": powered}
                )
                + "\n"
            )
            for f in frames:
                if (
                    any(-2e9 < f.ns - e < 0.25e9 for e in edges)
                    or not edges
                    and drive
                    and abs(f.ns - first - 2e9) < 2e9
                ):
                    out.write(json.dumps([f.ns, f.callback, f.rear, f.clear]) + "\n")
    return {
        "session": path.parent.name,
        "pairs": len(pairs),
        "unmatched": sum(map(len, meters)) - 2 * len(pairs),
        "rejected": rejected,
        "edges": edges,
        "fixed_requests": laps,
        "max_abs_v": max((abs(v) for t, v in volts), default=None),
        "peak_a": [max((m.rms_a for m in channel), default=None) for channel in meters],
        "cues": dict(cues(features, frames)),
    }


def model(laps: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Empirical points for the same consist and direction. No extrapolation."""
    points: list[dict[str, Any]] = []
    for pwm in sorted({r["inferred_pwm"] for r in laps}):
        group: list[dict[str, Any]] = [r for r in laps if r["inferred_pwm"] == pwm]
        seconds: list[float] = [r["seconds"] for r in group]
        points.append(
            {
                "pwm": pwm,
                "n": len(seconds),
                "s_sd": pstdev(seconds) if len(group) > 1 else None,
                "direction": "left",
                "laps_per_s": 1 / mean(seconds),
                **{
                    k: mean(r[k] for r in group)
                    for k in ("request", "measured", "station", "far", "seconds")
                },
            }
        )
    return points


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("sessions", nargs="+", type=Path)
    parser.add_argument("--fixtures", type=Path)
    args: argparse.Namespace = parser.parse_args()
    results: list[dict[str, Any]] = [
        analyze(
            p / "samples.jsonl",
            args.root / "reports" / "acoustics" / p.name / "features.csv",
            args.fixtures / (p.name + ".jsonl") if args.fixtures else None,
        )
        for p in args.sessions
    ]
    print(
        json.dumps(
            {
                "sessions": results,
                "model": model(
                    [lap for result in results for lap in result["fixed_requests"]]
                ),
            },
            indent=2,
        )
    )
