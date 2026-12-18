################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Time-bounded air observations and independent sliding door evidence."""

from __future__ import annotations

import json
import math
from collections import defaultdict
from datetime import date
from datetime import datetime
from datetime import timezone
from pathlib import Path
from statistics import median

from oasis_perception.acoustics.telemetry import Row


NS: int = 10**9
STEP: int = 30 * NS
MARGIN: int = 90 * 60 * NS
AIRLAB: dict[str, tuple[str, str]] = {
    "temperature_degc": ("BME280", "°C"),
    "relative_humidity_percent": ("BME280", "% RH"),
    "pressure_pa": ("BME280", "Pa"),
    "eco2_ppm": ("ENS160 equivalent CO₂", "ppm"),
    "tvoc_ppb": ("ENS160", "ppb"),
    "air_quality_index": ("ENS160", "index"),
}
WEATHER: str = "weather.forecast_home"
UNKNOWN: str = "unknown"


def records(path: Path) -> list[Row]:
    if not path.is_file():
        return []
    with path.open() as stream:
        return [
            json.loads(line) for line in stream if line.strip() and line.endswith("\n")
        ]


def inventory(folder: Path) -> dict[str, Row]:
    config: Path = folder / "sensors.json"
    settings: Row = json.loads(config.read_text()) if config.exists() else {}
    sensors: dict[str, Row] = {
        key: {
            "sensor": "abn-007000 " + sensor,
            "source": "/oasis/airlab/" + key,
            "location": settings.get("airlab", UNKNOWN),
            "unit": unit,
            "ttl_s": 10,
            "clock": "DDS writer or receipt",
            "measured": True,
        }
        for key, (sensor, unit) in AIRLAB.items()
    }
    for attr, unit in (("temperature", "°F"), ("humidity", "% RH")):
        sensors[WEATHER + "." + attr] = {
            "sensor": "MET Norway estimate",
            "source": WEATHER,
            "location": "outdoor estimate",
            "unit": unit,
            "ttl_s": 5400,
            "clock": "HA last_updated",
            "measured": False,
        }
    sensors.update(settings.get("additional", {}))
    return sensors


def read_air(
    folder: Path, sensors: dict[str, Row], windows: list[tuple[int, int]] | None = None
) -> dict[str, list[Row]]:
    data: dict[str, list[Row]] = {key: [] for key in sensors}
    for path in sorted(folder.glob("air-*.jsonl")):
        # Skip whole UTC journals away from sessions and training cycles
        if windows and path.stem[4:5].isdigit():
            day: date = date.fromisoformat(path.stem[4:])
            midnight: int = (
                int(
                    datetime(
                        day.year, day.month, day.day, tzinfo=timezone.utc
                    ).timestamp()
                )
                * NS
            )
            if not any(
                start < midnight + 86405 * NS and end >= midnight - 5 * NS
                for start, end in windows
            ):
                continue
        for r in records(path):
            if r["key"] in sensors and (
                not windows
                or any(start <= r["stamp_ns"] < end for start, end in windows)
            ):
                data[r["key"]].append(r)
    for rows in data.values():
        rows.sort(key=lambda r: r["stamp_ns"])
    return data


def usable(r: Row, sensor: Row) -> bool:
    return (
        r.get("value") is not None
        and math.isfinite(r["value"])
        and r["unit"] == sensor["unit"]
        and r.get("valid", True)
    )


def history(
    data: dict[str, list[Row]], sensors: dict[str, Row], start: int, end: int
) -> Row:
    result: Row = {}
    for key, rows in data.items():
        sensor: Row = sensors[key]
        selected: list[Row] = [r for r in rows if start <= r["stamp_ns"] < end]
        gaps: list[list[int]] = []
        cursor: int = start
        for r in selected:
            if not usable(r, sensor):
                continue
            t: int = r["stamp_ns"]
            if t > cursor:
                gaps.append([cursor, t])
            cursor = t + sensor["ttl_s"] * NS
        if cursor < end:
            gaps.append([cursor, end])
        result[key] = {**sensor, "gaps_ns": gaps, "rows": selected}
    return result


def observations(folder: Path) -> list[Row]:
    """Use bounded, nonoverlapping evidence. A cycle includes both closed flanks."""
    labels: list[Row] = sorted(
        records(folder / "observed.jsonl"), key=lambda r: r["start_ns"]
    )
    end: int = 0
    for r in labels:
        start: int = r["start_ns"]
        if r["source"] not in ("operator", "contact", "camera") or not r.get(
            "evidence"
        ):
            raise ValueError("Door source and evidence required")
        if start < end or start >= r["end_ns"]:
            raise ValueError("Door observations must be disjoint and bounded")
        end = r["end_ns"]
        if "opened_ns" in r:
            if not start < r["opened_ns"] < r["closed_ns"] < end:
                raise ValueError("Invalid sliding door cycle")
        elif r.get("state") not in ("open", "closed"):
            raise ValueError("Missing door state")
    return labels


def observed(labels: list[Row], start: int, end: int) -> str:
    for r in labels:
        if r["start_ns"] <= start and end <= r["end_ns"]:
            if "opened_ns" not in r:
                return str(r["state"])
            if end <= r["opened_ns"] or start >= r["closed_ns"]:
                return "closed"
            if start >= r["opened_ns"] and end <= r["closed_ns"]:
                return "open"
    return UNKNOWN


def blocks(
    data: dict[str, list[Row]], sensors: dict[str, Row]
) -> dict[int, dict[str, float]]:
    # Only measured indoor air enters the model. Use trailing, complete bins.
    result: dict[int, dict[str, float]] = defaultdict(dict)
    for key, rows in data.items():
        sensor: Row = sensors[key]
        if (
            sensor["location"] != "indoor"
            or not sensor["measured"]
            or key
            not in (
                "temperature_degc",
                "relative_humidity_percent",
                "co2_ppm",
                "pm25_ug_m3",
            )
        ):
            continue
        grouped: dict[int, list[Row]] = defaultdict(list)
        for r in rows:
            if usable(r, sensor):
                grouped[(r["stamp_ns"] // STEP + 1) * STEP].append(r)
        for t, group in grouped.items():
            if (
                group[-1]["stamp_ns"] - group[0]["stamp_ns"] >= STEP // 2
                and t - group[-1]["stamp_ns"] <= sensor["ttl_s"] * NS
            ):
                result[t][key] = float(median(r["value"] for r in group))
    return result


def fit(
    bins: dict[int, dict[str, float]], training: list[Row]
) -> dict[str, tuple[float, float, float]]:
    groups: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    for t, values in bins.items():
        state: str = observed(training, t - STEP, t)
        if state != UNKNOWN:
            for key, value in values.items():
                groups[key][state].append(value)
    model: dict[str, tuple[float, float, float]] = {}
    for key, states in groups.items():
        a, b = states["closed"], states["open"]
        if min(len(a), len(b)) < 3:
            continue
        lo, hi = median(a), median(b)
        scatter: float = max(
            median(abs(v - lo) for v in a), median(abs(v - hi) for v in b)
        )
        if abs(hi - lo) > 2 * scatter:
            model[key] = (lo, hi, scatter)
    return model


def predict(
    model: dict[str, tuple[float, float, float]], values: dict[str, float]
) -> str:
    votes: set[str] = set()
    for key, (lo, hi, _) in model.items():
        if key in values:
            x: float = (values[key] - lo) / (hi - lo)
            if -0.5 <= x <= 0.35:
                votes.add("closed")
            elif 0.65 <= x <= 1.5:
                votes.add("open")
            else:
                return UNKNOWN
    return (
        votes.pop()
        if len(votes) == 1 and len(values.keys() & model.keys()) == len(model)
        else UNKNOWN
    )


def score(cycle: Row, series: dict[int, str]) -> Row:
    delay: Row = {"open": None, "closed": None}
    errors: int = 0
    unknown: int = 0
    previous: str = UNKNOWN
    start, end = cycle["start_ns"], cycle["end_ns"]
    for t in range(start // STEP * STEP, end, STEP):
        state: str = series.get(t, UNKNOWN)
        if state == UNKNOWN:
            unknown += min(end, t + STEP) - max(start, t)
        elif previous != UNKNOWN and state != previous:
            event: int = cycle["opened_ns" if state == "open" else "closed_ns"]
            if (
                t >= event
                and observed([cycle], t, t + 1) == state
                and delay[state] is None
            ):
                delay[state] = (t - event) / NS
            else:
                errors += 1
        previous = state
    return {
        "start_ns": start,
        "delay_s": delay,
        "false_transitions": errors,
        "unknown_s": unknown / NS,
        "total_s": (end - start) / NS,
    }


def estimate(labels: list[Row], bins: dict[int, dict[str, float]]) -> Row:
    cycles: list[Row] = [r for r in labels if "opened_ns" in r]
    folds: list[Row] = []
    series: dict[int, str] = {}
    # Keep only out-of-fold predictions inside labelled cycles. Exclude bins
    # crossing either boundary from fitting and evaluation.
    if len(cycles) >= 2:
        model: dict[str, tuple[float, float, float]] = fit(bins, cycles)
        series = {t: predict(model, v) for t, v in bins.items()}
        for held in cycles:
            training: list[Row] = [c for c in cycles if c != held]
            fitted: dict[str, tuple[float, float, float]] = fit(bins, training)
            for t in range(held["start_ns"] // STEP * STEP, held["end_ns"], STEP):
                series[t] = (
                    predict(fitted, bins.get(t, {}))
                    if t - STEP >= held["start_ns"]
                    else UNKNOWN
                )
            folds.append({**score(held, series), "features": list(fitted)})
    return {"cycles": len(cycles), "folds": folds, "predictions": series}
