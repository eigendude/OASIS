################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Build a portable cross-session room study alongside existing acoustic reports."""

from __future__ import annotations

import argparse
import fcntl
import json
import os
from pathlib import Path

import numpy as np
from oasis_perception.acoustics import air
from oasis_perception.acoustics.indoor import MARGIN
from oasis_perception.acoustics.indoor import Context
from oasis_perception.acoustics.indoor import Trial
from oasis_perception.acoustics.indoor import equivalent
from oasis_perception.acoustics.indoor import features
from oasis_perception.acoustics.indoor import session_data
from oasis_perception.acoustics.indoor import sustained
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.report import listening_path
from oasis_perception.acoustics.report import listening_samples
from oasis_perception.acoustics.room_environment import align
from oasis_perception.acoustics.room_environment import door_pairs
from oasis_perception.acoustics.room_environment import motor_stats
from oasis_perception.acoustics.room_page import PAGE
from oasis_perception.acoustics.study_queue import enqueue
from oasis_perception.acoustics.telemetry import Row


def study(state: Path, root: Path, sessions: list[Path]) -> Row:
    source: Path = state / "idle-review"
    idle: Trial = Trial(
        source, features(source / "features.csv"), Context(state / "unused"), 0
    )
    # Use only the first four seconds to set the detector. No overlap with tests
    idle.threshold = float(np.percentile(idle.whine[:121], 95)) + MARGIN
    held: list[int] = idle.parked(128)
    peak: int = max(
        range(len(idle.rows)), key=lambda i: float(idle.rows[i]["pwm1_dbfs"])
    )
    example: Row = idle.comparison(
        max(0, min(peak - 10, len(idle.rows) - 24)),
        [i for i in held if abs(i - peak) > 24],
    )
    example.update(
        tone_t=idle.t[peak],
        peak=float(idle.rows[peak]["pwm1_dbfs"]),
        label="unattributed",
    )
    labels: list[Row] = air.observations(state / "air")
    sensors: dict[str, Row] = air.inventory(state / "air")
    windows: list[tuple[int, int]] = [(r["start_ns"], r["end_ns"]) for r in labels]
    for source_session in sessions:
        manifest: Row = json.loads((source_session / "manifest.yaml").read_text())
        windows.append(
            (manifest["started_ns"] - air.MARGIN, manifest["ended_ns"] + air.MARGIN)
        )
    data: dict[str, list[Row]] = air.read_air(state / "air", sensors, windows)
    estimates: Row = air.estimate(labels, air.blocks(data, sensors))
    runs: list[Row] = []
    for session in sessions:
        folder: Path = root / session.name
        if (folder / "shadow.csv").is_file():
            runs.append(
                session_data(
                    session,
                    folder,
                    Context(state / "context" / (session.name + ".jsonl"), labels),
                    idle.threshold,
                )
            )
            align(folder, runs[-1], labels, sensors, data, estimates)
    if not runs:
        raise ValueError("No reviewed sessions")
    pcm: np.ndarray = listening_samples(listening_path(source, "idle-baseline"))
    gain: float = min(
        [r["gain"] for r in runs]
        + [-3 - 20 * float(np.log10(max(1, np.max(np.abs(pcm.astype(float)))) / 32768))]
    )
    listening_copy(
        root / "parked.flac",
        np.rint(pcm.astype(float) * 10 ** (gain / 20)).astype("<i2"),
    )
    passed: list[Row] = []
    for run in runs:
        for p in run["passes"]:
            if p["witness"] and p["return"] and p["powered"]:
                p.update(run=run["run"], session=run["id"])
                passed.append(p)
    pairs: list[Row] = []
    for i, a in enumerate(passed):
        for b in passed[:i]:
            if equivalent(a, b):
                pairs.append(
                    {
                        "a": a["session"],
                        "b": b["session"],
                        "first": a["trial"],
                        "second": b["trial"],
                        "delta": round(a["whine"] - b["whine"], 2),
                    }
                )
    return {
        "doors": door_pairs(runs),
        "cycles": estimates["cycles"],
        "validation": estimates["folds"],
        "motors": motor_stats(passed),
        "runs": runs,
        "pairs": pairs,
        "example": example,
        "gain": gain,
        "threshold": idle.threshold,
        "held": len(held),
        "idle_hits": sum(
            int(sustained(idle.whine[idle.indices(i)], idle.threshold)) for i in held
        ),
    }


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("sessions", type=Path, nargs="+")
    args: argparse.Namespace = parser.parse_args()
    os.umask(0o077)
    with (args.state / "room-render.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        render(args)


def render(args: argparse.Namespace) -> None:
    result: Row = study(args.state, args.root, args.sessions)
    data: str = json.dumps(result, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    page: Path = args.root / "room.html"
    tmp: Path = args.root / ".room.html.new"
    tmp.write_text(PAGE.replace("/*DATA*/", data))
    tmp.replace(page)
    if (args.state / "queue-enabled").exists():
        enqueue(args.state, args.root, args.sessions, result)
    print(page)


if __name__ == "__main__":
    main()
