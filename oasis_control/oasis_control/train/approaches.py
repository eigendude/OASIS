################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline error audit. Compare past predictions with withheld rear exposures."""

from __future__ import annotations

import argparse
import json
from bisect import bisect_right
from collections import deque
from pathlib import Path
from typing import Any

from oasis_control.measurement.replay import records
from oasis_control.train.estimate import Dynamics
from oasis_control.train.estimate import Estimate
from oasis_control.train.estimate import Response
from oasis_control.train.observations import CROSSING_GAP
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import TRACK_GAP


# Reference speeds local to the incoming panel, distinct from route means
# and applicable only on Motor 01 with the rebuilt boxcar
REFERENCE: Dynamics = Dynamics(
    {46: 105, 53: 210, 55: 220, 57: 235, 58: 235}, 0.5, 0.06, 0.25, 0.04
)


def extract(path: Path) -> list[list[float]]:
    frames: list[tuple[int, float]] = []
    rail: list[tuple[int, float]] = []
    drive: list[tuple[int, int]] = []
    for r in records(path):
        t: int = r.source_ns or r.received_ns
        if r.topic == "/oasis/station/boxcar_motion":
            m: dict[str, Any] = json.loads(r.message["data"])
            if m.get("return_mm") is not None:
                frames.append((m["stamp_ns"], m["return_mm"]))
        elif r.topic == "/oasis/station/traction_state":
            drive.append((t, int(r.message["duty_cycle"] * 1023)))
        elif r.topic == "/oasis/station/traction_voltage":
            rail.append((t, r.message["data"]))
    if not any(p > 0 for _, p in drive) or not rail:
        return []
    drive.sort()
    rail.sort()
    result: list[list[float]] = []
    first: int = next(t for t, p in drive if p > 0)
    for stamp, x in sorted(frames):
        # Exclude initial departure. Even a 20 s lap takes longer than this
        if stamp - first < 10e9 or stamp < rail[0][0]:
            continue
        count: int = drive[bisect_right(drive, (stamp, 256)) - 1][1]
        volts: float = rail[bisect_right(rail, (stamp, float("inf"))) - 1][1]
        result.append([(stamp - first) / 1e9, x, count, volts])
    return result


def errors(
    frames: list[list[float]], model: Dynamics = REFERENCE
) -> list[dict[str, float]]:
    result: list[dict[str, float]] = []
    for n in range(2, len(frames)):
        t, x, count, _ = frames[n]
        a, b = frames[n - 2 : n]
        if not (
            0 < t - b[0] <= FRAME_GAP
            and 0 < b[0] - a[0] <= FRAME_GAP
            and a[1] > b[1] + NOISE_MM
            and b[1] > x + NOISE_MM
            and count in model.speeds
        ):
            continue
        history: deque[Response] = deque()
        v: float = (x - b[1]) / (t - b[0])
        for u, y, pwm, volts in frames[n + 1 :]:
            if (
                not 0 < u - (history[-1].end if history else t) <= FRAME_GAP
                or u - t > 2
            ):
                break
            history.append(Response(u, int(pwm), int(pwm), volts))
            prediction: Estimate | None = model.predict(x, v, t, history, t - b[0])
            if prediction is not None:
                result.append(
                    {
                        "seconds": u - t,
                        "error": abs(y - prediction.x),
                        "radius": prediction.radius,
                        "distance": abs(prediction.x - x),
                        "braked": float(not pwm),
                        "count": count,
                    }
                )
    return result


def sparse_errors(clip: list[list[float]]) -> list[tuple[float, float]]:
    """Thin a measured moving pass. Return bracket width (s) and edge error (ms)."""
    result: list[tuple[float, float]] = []
    for n in range(1, len(clip)):
        u, y, *_ = clip[n - 1]
        t, x, count, _ = clip[n]
        if not (x <= 0 < y and 0 < t - u <= FRAME_GAP and count > 0):
            continue
        dense: float = u + (t - u) * y / (y - x)
        for a, b, h, _ in clip[:n]:
            for c, d, j, _ in clip[n:]:
                if (
                    b > NOISE_MM
                    and d < -NOISE_MM
                    and 0 < c - a <= 1
                    and h == j == count
                ):
                    result.append(
                        (c - a, 1000 * abs(dense - (a + (c - a) * b / (b - d))))
                    )
    return result


def summarize(rows: list[dict[str, float]]) -> dict[str, Any]:
    report: dict[str, Any] = {}
    for name, low, high in (
        ("0-150ms", 0, 0.15),
        ("150-350ms", 0.15, 0.35),
        ("350-600ms", 0.35, 0.6),
        ("600-1000ms", 0.6, 1),
        ("1000-2000ms", 1, 2.01),
    ):
        group: list[dict[str, float]] = [r for r in rows if low <= r["seconds"] < high]
        e: list[float] = sorted(r["error"] for r in group)
        report[name] = {
            "n": len(e),
            "median_p95_max_mm": (
                [round(e[round(p * (len(e) - 1))], 3) for p in (0.5, 0.95, 1)]
                if e
                else []
            ),
            "outside": sum(r["error"] > r["radius"] for r in group),
        }
    return report


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", nargs="+", type=Path)
    parser.add_argument("--save", type=Path)
    args: argparse.Namespace = parser.parse_args()
    clips: dict[str, list[list[float]]] = {
        p.name: extract(p / "samples.jsonl") for p in args.sessions
    }
    if args.save:
        with args.save.open("x") as stream:
            json.dump(clips, stream)
    all_errors: list[dict[str, float]] = [
        r for clip in clips.values() for r in errors(clip)
    ]
    report: dict[str, Any] = {
        "rolling": summarize([r for r in all_errors if r["count"] != 46]),
        "approach": summarize(
            [r for r in all_errors if r["count"] == 46 and not r["braked"]]
        ),
        "after_zero": summarize(
            [r for r in all_errors if r["count"] == 46 and r["braked"]]
        ),
    }
    edges: list[tuple[float, float]] = [
        pair for clip in clips.values() for pair in sparse_errors(clip)
    ]
    for low, high in ((0.0, TRACK_GAP), (TRACK_GAP, CROSSING_GAP), (CROSSING_GAP, 1.0)):
        ms: list[float] = [e for gap, e in edges if low < gap <= high]
        report[f"bracket_{low}-{high}s"] = {
            "n": len(ms),
            "worst_ms": max(ms, default=None),
        }
    print(json.dumps(report, indent=2))
