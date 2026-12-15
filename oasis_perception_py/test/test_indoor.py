################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Room study regressions. No live microphone, browser or traction required."""

import json
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.indoor import Context
from oasis_perception.acoustics.indoor import equivalent
from oasis_perception.acoustics.indoor import sustained
from oasis_perception.acoustics.indoor import whine
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.spectrum import PWM
from oasis_perception.acoustics.spectrum import SIZE
from oasis_perception.acoustics.spectrum import features
from oasis_perception.acoustics.telemetry import Row


def test_parked_5729_peak_is_insufficient() -> None:
    # The idle 5.729 s peak was -80.716 dBFS, with no train movement
    levels: np.ndarray = np.asarray([-95, -96, -80.716, -85, -94, -94])
    assert not sustained(levels, -86.6)
    assert sustained(np.asarray([-48, -49, -48, -48, -100, -100]), -86.6)


def test_whine_band_is_rms_power() -> None:
    time: np.ndarray = np.arange(SIZE) / RATE
    samples: np.ndarray = np.rint(4096 * np.sin(2 * np.pi * PWM * time)).astype("<i2")
    row, spectrum = features(samples)
    assert abs(whine(spectrum[None, :])[0] - row["rms_dbfs"]) < 0.01


def test_position_and_signed_speed() -> None:
    sample: Row = {"motor": "01", "velocity": -83, "x": 66, "landmark": "front_mm"}
    other: Row = {**sample, "motor": "02", "velocity": -84, "x": 71}
    assert equivalent(sample, other)
    changes: list[Row] = [
        {"velocity": 83},
        {"velocity": -102},
        {"x": 42},
        {"x": None},
        {"motor": "01"},
        {"landmark": "mm"},
    ]
    for change in changes:
        assert not equivalent(sample, {**other, **change})


def test_route_change_while_playing(tmp_path: Path) -> None:
    journal: Path = tmp_path / "session.jsonl"
    entries: list[Row] = [
        {
            "kind": "spotify",
            "stamp_ns": 10,
            "state": "playing",
            "progress_ms": 0,
            "uri": "same",
        },
        {
            "kind": "output",
            "stamp_ns": 12,
            "name": "MacBook Pro Speakers",
            "internal_volume_pct": 50,
        },
        {"kind": "fans", "stamp_ns": 13, "host": "device", "rpm": {"fan2": 0}},
        {"kind": "output", "stamp_ns": 19, "name": "SAMSUNG"},
    ]
    journal.write_text("".join(json.dumps(r) + "\n" for r in entries))
    context: Context = Context(journal)
    assert context.at(9)["spotify"] is None
    assert context.at(13)["output"]["internal_volume_pct"] == 50
    assert context.at(19)["spotify"]["progress_ms"] == 0
    assert context.at(19)["output"]["name"] == "SAMSUNG"
    assert "internal_volume_pct" not in context.at(19)["output"]
    assert context.at(19)["fans"]["device"]["fan2"] == 0
    assert context.at(3000000000)["output"] is None
    assert context.at(6000000000)["spotify"] is None
    assert not context.at(6000000000)["fans"]
