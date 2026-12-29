# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Study screens preserve interruptions, common support and direction."""

import pytest

from oasis_control.train.characterization import FixedInput
from oasis_control.train.characterization import Placement
from oasis_control.train.characterization import StartRegion
from oasis_control.train.characterization import gate_speed
from oasis_control.train.reachability import Interval
from oasis_control.train.reachability import Leg


def test_match_whole_interval() -> None:
    trial: StartRegion = StartRegion(
        Interval(0, 1),
        Interval(0.1, 0.9),
        Interval(0.2, 0.8),
        Leg(Interval(-0.2, 0), None),
    )
    assert trial.allowed() == Interval(0.1 + 0.2, 0.8)
    options: dict[str, bool] = {
        "stopped": False,
        "confirmed_zero": True,
        "verified_rest": True,
        "same_configuration": True,
    }
    assert trial.reuse(Interval(0.32, 0.4), **options) == Placement.REUSE
    assert trial.reuse(Interval(0.29, 0.4), **options) == Placement.UNKNOWN
    assert trial.reuse(Interval(0.1, 0.2), **options) == Placement.RELOCATE
    assert trial.reuse(None, **options) == Placement.UNKNOWN
    for flag in ("confirmed_zero", "verified_rest", "same_configuration"):
        assert (
            trial.reuse(Interval(0.32, 0.4), **{**options, flag: False})
            == Placement.UNKNOWN
        )
    assert trial.reuse(None, **{**options, "stopped": True}) == Placement.STOPPED


def test_fixed_input() -> None:
    gate: FixedInput = FixedInput(15, 28, -50, 10)
    assert gate.supported(((8, 0), (10, -50), (20, -50), (30, -50), (33, 0)))
    assert not gate.supported(((10, -50), (30, -50)))
    assert not gate.supported(((10, -50), (20, 50), (30, -50)))
    assert not gate.supported(((10, -50), (20, -50), (30, 0)))
    assert not gate.supported(((20, -50), (30, -50)))
    assert not gate.supported(())
    with pytest.raises(ValueError):
        gate.supported(((15, -50), (15, -50)))
    with pytest.raises(ValueError):
        FixedInput(10, 20, 0, 10)


def test_shared_gate_error() -> None:
    assert (
        gate_speed(
            2, 10**9, distance_sd_m=0.02, elapsed_sd_s=0.01, correlation=1
        ).sigma_m_s
        == 0
    )
    assert gate_speed(
        -2, 10**9, distance_sd_m=0.02, elapsed_sd_s=0.01, correlation=1
    ).sigma_m_s == pytest.approx(0.04)
    with pytest.raises(ValueError):
        gate_speed(1, 0, distance_sd_m=0, elapsed_sd_s=0.01, correlation=0)
