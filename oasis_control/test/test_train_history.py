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
    assert len(edges) == 5
    assert [(b - a) / 1e9 for a, b in zip(edges, edges[1:])] == pytest.approx(
        [49.018797, 48.687741, 48.864391, 46.919195]
    )


def test_flying_and_queued_exposures() -> None:
    frames, powered = load("93ad4495")
    assert not powered
    a, b = crossings(frames)
    # Interpolation of the rear at print center uses a different definition
    # from the operator's board edge, within one nominal exposure
    assert (b - a) / 1e9 == pytest.approx(41.866166, abs=1 / 15)
    frames.insert(45, replace(frames[0], callback=frames[44].callback))
    assert crossings(frames) == [a, b]
