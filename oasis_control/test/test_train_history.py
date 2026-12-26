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

from oasis_control.train.history import Exposure
from oasis_control.train.history import crossings


def load(suffix: str) -> tuple[list[Exposure], list[list[float]]]:
    path: Path = next(Path(__file__).with_name("train").glob("*-" + suffix + ".jsonl"))
    with path.open() as stream:
        header: dict[str, list[list[float]]] = json.loads(next(stream))
        return [Exposure(*json.loads(row)) for row in stream], header["powered"]


def test_covered_entry_preserves_return_without_claiming_a_stall() -> None:
    frames, _ = load("ddda1b91")
    edges: list[int] = crossings(frames)
    # Original closed-clip interpolation at print center, in Unix ns
    assert edges == [
        1797326090497953268,
        1797326139516750665,
        1797326188204491503,
        1797326237068882623,
        1797326283988077488,
    ]
    assert [(b - a) / 1e9 for a, b in zip(edges, edges[1:])] == pytest.approx(
        [49.018797, 48.687741, 48.864391, 46.919195]
    )


def test_flying_and_queued_exposures() -> None:
    frames, powered = load("93ad4495")
    assert not powered
    a, b = crossings(frames)
    assert (a, b) == (1797403143743864087, 1797403185590971225)
    # Interpolation of the rear at print center uses a different definition
    # from the operator's board edge, within one nominal exposure
    assert (b - a) / 1e9 == pytest.approx(41.866166, abs=1 / 15)
    frames.insert(45, replace(frames[0], callback=frames[44].callback))
    assert crossings(frames) == [a, b]
