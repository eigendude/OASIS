# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Registered grades and wheel-by-wheel transitions."""
import math

import pytest

from oasis_control.train import station_grade as g
from oasis_control.train.feasibility import Movement


def test_station_grade() -> None:
    for j, h in enumerate(g.Z[:-1]):
        assert g.surface(j * g.STEP) == pytest.approx(
            (h, (0.05, 0, -0.05, -0.025, 0)[j])
        )
    q = g.geometry(0.2238817211533378)
    assert q["grade"] == pytest.approx([0, -0.05, -0.05, -0.05])
    assert q["gravity_m_s2"] == pytest.approx(0.75 * g.G * math.sin(math.atan(0.05)))
    assert q["contact_pitch_rad"] != q["chord_pitch_rad"] < 0
    assert g.geometry(0.224, (1.0, 0.0, 0.0, 0.0))["gravity_m_s2"] == 0
    events = g.crossings(0.224, 0.140)
    assert [(e["wheel"], e["joint"]) for e in events] == [(1, 2)]
    assert g.crossings(0.1, 0.27) == g.crossings(0.27, 0.1)[::-1]
    with pytest.raises(ValueError):
        g.geometry(-0.1)
    with pytest.raises(ValueError):
        g.geometry(0.2, (0.1,) * 4)


def test_stripe_sweep() -> None:
    for n in range(-250, 1051):
        x = n / 10
        for d in ("forward", "reverse"):
            r = Movement(d).station(x, 59, 150)
            for k in ("rear_model_mm", "alternative_projection_mm"):
                assert len(g.geometry(r[k] / 1000)["grade"]) == 4
            assert Movement(d).station(x, 59, 75)["required_mm"] == pytest.approx(
                r["required_mm"]
            )
