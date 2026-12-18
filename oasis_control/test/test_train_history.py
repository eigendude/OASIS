################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from oasis_control.train.control import Inputs
from oasis_control.train.control import Motion
from oasis_control.train.history import Exposure
from oasis_control.train.history import crossings
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import experiment


def load(suffix: str) -> tuple[list[Exposure], list[list[float]]]:
    path: Path = next(Path(__file__).with_name("train").glob("*-" + suffix + ".jsonl"))
    with path.open() as stream:
        header: dict[str, list[list[float]]] = json.loads(next(stream))
        return [Exposure(*json.loads(row)) for row in stream], header["powered"]


def test_flying_and_queued_exposures() -> None:
    frames, powered = load("93ad4495")
    assert not powered
    a, b = crossings(frames)
    # Interpolation of the rear at print center uses a different definition
    # from the operator's board edge, within one nominal exposure
    assert (b - a) / 1e9 == pytest.approx(41.866166, abs=1 / 15)
    frames.insert(45, replace(frames[0], callback=frames[44].callback))
    assert crossings(frames) == [a, b]


@pytest.mark.parametrize(
    "suffix,loaded,departed",
    [("cca33a6e", True, False), ("b1818f49", False, False), ("2550450c", False, True)],
)
def test_start_evidence(suffix: str, loaded: bool, departed: bool) -> None:
    frames, powered = load(suffix)
    assert not crossings(frames)
    m: Motion = experiment().motion
    # Replay through the passive decision path. No applied count was sensed
    for f in frames:
        t: float = (f.callback - frames[0].ns) / 1e9
        view: Sample[View] = Sample(
            (f.ns - frames[0].ns) / 1e9, t, t, View(f.rear, f.clear)
        )
        assert not m.step(Inputs(t, view=view), 59).pwm
    assert m.pose.x is not None and frames[0].rear is not None
    assert (frames[0].rear - m.pose.x > 8) == departed
    stamp, count, volts, a, b = powered[-1]
    assert volts > 1 and count > 0 and stamp > 0
    assert Feed(a, b).loaded() == loaded
