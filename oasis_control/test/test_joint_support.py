################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Verify timing, joint SI propagation and unavailable evidence."""

from __future__ import annotations

import json
import math
from typing import Any

import pytest

from oasis_control.measurement.support import Branches
from oasis_control.measurement.support import Joint
from oasis_control.measurement.support import Reading
from oasis_control.measurement.support import agreement
from oasis_control.measurement.support import difference_sd


def test_shared_reference() -> None:
    series: Joint = Joint(25)
    row: dict[str, Any] = {}
    for i in range(25):
        x: float = 1 + i / 10
        row = series.measure(
            1_000_000_000 + 40_000_000 * i, 59, (x, 2 * x, x / (2 * x)), ((0, 1),)
        )
    assert row["n"] == 25 and row["sample_sd"][2] == 0
    a, b, _ = row["sample_sd"]
    assert row["cov"][0] == pytest.approx(a * b)
    assert difference_sd(a, b, a * b) == pytest.approx(a)
    assert series.measure(1, 59, (), ())["quality"] == "late"
    assert series.measure(2_000_000_000, 68, (1.0,), ())["n"] == 1
    assert series.measure(2_040_000_000, None, (), ())["n"] == 0
    assert series.measure(2_080_000_000, 68, (1.0,), ())["n"] == 1
    assert series.measure(2_180_000_000, 68, (1.0,), ())["n"] == 1


def test_meter_support() -> None:
    pair: Branches = Branches(False)
    row: dict[str, Any] | None = None
    for n in range(3):
        ns: int = 100_000_000 + 33_333_333 * n
        a: Reading = Reading(0.2, 0.1, 0.08 * n, ns + 1000, True)
        b: Reading = Reading(0.18, 0.05, -0.08 * n, ns + 2000, True)
        assert pair.add(ns, 1, b, 0) is None
        assert pair.add(ns, 1, b, 0) is None
        row = pair.add(ns, 0, a, 0)
    assert row and row["sample_sd"][6] == 0 and row["cov"][2] < 0
    assert row["first_report_ns"] == 100_000_000
    assert (pair.add(ns, 1, a, 0) or {})["quality"] == "conflict"
    assert pair.add(ns, 0, a, 0) is None
    assert pair.add(ns + 1, 0, a, 0) is None
    row = pair.add(ns + 1, 1, Reading(0, 0, math.nan, ns, False), 0)
    assert row and row["quality"] == "invalid" and row["values"] is None
    json.dumps(row, allow_nan=False)


def test_contrast() -> None:
    assert agreement(0.001, 0.01, 0.002, 0.003) == "CONSISTENT"
    assert agreement(0.001, 0.01, 0.002, 0.008) == "INCONCLUSIVE"
    assert agreement(0.076468, 0.056, 0.01) == "INCONSISTENT"
    assert agreement(0.001, 0.01, math.nan) == "INCONCLUSIVE"
    assert agreement(2.681639130 - 2.623868, 0.064, 0.024482) == "INCONCLUSIVE"
