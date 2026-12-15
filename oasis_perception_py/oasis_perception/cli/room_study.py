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
import json
import wave
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.indoor import MARGIN
from oasis_perception.acoustics.indoor import Context
from oasis_perception.acoustics.indoor import Trial
from oasis_perception.acoustics.indoor import equivalent
from oasis_perception.acoustics.indoor import features
from oasis_perception.acoustics.indoor import session_data
from oasis_perception.acoustics.indoor import sustained
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.room_page import PAGE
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
    runs: list[Row] = []
    for session in sessions:
        folder: Path = root / session.name
        if (folder / "shadow.csv").is_file():
            runs.append(
                session_data(
                    session,
                    folder,
                    Context(state / "context" / (session.name + ".jsonl")),
                    idle.threshold,
                )
            )
    if not runs:
        raise ValueError("No reviewed sessions")
    with wave.open(str(source / "idle-baseline.wav")) as f:
        pcm: np.ndarray = np.frombuffer(f.readframes(f.getnframes()), dtype="<i2")
    gain: float = min(
        [r["gain"] for r in runs]
        + [-3 - 20 * float(np.log10(max(1, np.max(np.abs(pcm.astype(float)))) / 32768))]
    )
    listening_copy(
        root / "parked.wav",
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
    result: Row = study(args.state, args.root, args.sessions)
    data: str = json.dumps(result, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    page: Path = args.root / "room.html"
    tmp: Path = args.root / ".room.html.new"
    tmp.write_text(PAGE.replace("/*DATA*/", data))
    tmp.replace(page)
    print(page)


if __name__ == "__main__":
    main()
