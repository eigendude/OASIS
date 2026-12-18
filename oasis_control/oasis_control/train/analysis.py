################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Reproducible, offline exports from the native bag and session settings."""

from __future__ import annotations

import csv
import json
from bisect import bisect_left
from collections.abc import Iterable
from pathlib import Path
from typing import Any

from oasis_control.train import topics
from oasis_control.train.monitor import SILENCE_NS
from oasis_control.train.monitor import Monitor
from oasis_control.train.passages import Passage
from oasis_control.train.passages import PassageDetector
from oasis_control.train.record import Record
from oasis_control.train.record import encode


# Seconds per minute times nanoseconds per second
NS_PER_MINUTE: int = 60 * 10**9


def _interval_status(monitor: Monitor, start: int, end: int) -> str:
    if end <= start or any(start <= stamp <= end for stamp in monitor.breaks):
        return "discontinuous"
    motion: list[tuple[int, str]] = monitor.motion
    left: int = bisect_left(motion, (start, ""))
    right: int = bisect_left(motion, (end, ""))
    if (
        left == right
        or motion[left][0] - start > SILENCE_NS
        or end - motion[right - 1][0] > SILENCE_NS
    ):
        return "unknown_motion"
    if any(
        motion[i][0] - motion[i - 1][0] > SILENCE_NS for i in range(left + 1, right)
    ):
        return "discontinuous"
    directions: set[str] = {state for _, state in motion[left:right]}
    if "inhibited_or_stopped" in directions or len(directions) > 1:
        return "ambiguous_motion"
    return "candidate"


def _passages(output: Path, monitor: Monitor) -> int:
    complete: int = 0
    last: int | None = None
    monitor.motion.sort()
    with (output / "passages.csv").open("x", newline="") as passes, (
        output / "laps.csv"
    ).open("x", newline="") as laps:
        edges: Any = csv.writer(passes)
        intervals: Any = csv.writer(laps)
        edges.writerow(
            ["obscured_ns", "visible_ns", "duration_ns", "status", "since_previous_ns"]
        )
        intervals.writerow(
            [
                "previous_obscured_ns",
                "obscured_ns",
                "interval_ns",
                "status",
                "candidate_laps_per_minute",
            ]
        )
        passage: Passage
        for passage in monitor.detector.passages:
            start: int | None = passage.obscured_ns
            interval: int | None = None
            if start is not None and passage.visible_ns is not None:
                complete += 1
                if last is not None:
                    interval = start - last
                    status: str = _interval_status(monitor, last, passage.visible_ns)
                    rate: float | None = (
                        NS_PER_MINUTE / interval
                        if status == "candidate" and interval > 0
                        else None
                    )
                    intervals.writerow([last, start, interval, status, rate])
                last = start
            edges.writerow(
                [
                    start,
                    passage.visible_ns,
                    passage.duration_ns,
                    passage.status,
                    interval,
                ]
            )
    return complete


def derive(
    records: Iterable[Record],
    output: Path,
    debounce: int,
    gap_ns: int,
    end_ns: int | None,
) -> dict[str, Any]:
    """Keep missing streams explicit. Never resample or join clocks by proximity."""
    last_ns: int = 0
    with (output / "events.jsonl").open("x") as events, (output / "samples.jsonl").open(
        "x"
    ) as samples:
        monitor: Monitor = Monitor(events, PassageDetector(debounce, gap_ns))
        for record in records:
            samples.write(encode(vars(record)) + "\n")
            monitor.observe(record)
            last_ns = record.received_ns
        monitor.finish(end_ns if end_ns is not None else last_ns)

    summary: dict[str, Any] = {
        "samples": {
            name: monitor.counts[name]
            for name in topics.TOPICS.keys() | monitor.counts.keys()
        },
        "missing_streams": sorted(
            set(topics.TOPICS) - topics.EVENT_TOPICS - monitor.counts.keys()
        ),
        "max_callback_gap_ns": monitor.max_gap_ns,
        "first_callback_ns": monitor.first_ns,
        "last_callback_ns": {
            name: record.received_ns for name, record in monitor.last.items()
        },
        "event_rows": dict(monitor.event_counts),
        "initial_fault_counts": monitor.first_fault_counts,
        "observed_faults": dict(monitor.faults),
        "supply_adc_saturated_samples": monitor.saturated,
        "complete_occlusions": _passages(output, monitor),
        "end_known": end_ns is not None,
        "last_sample_ns": last_ns or None,
    }
    with (output / "summary.json").open("x") as file:
        json.dump(summary, file, indent=2, sort_keys=True)
        file.write("\n")
    return summary
