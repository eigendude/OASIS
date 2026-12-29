# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Paired stationary pulse decision tests."""

from dataclasses import replace

import pytest

from oasis_control.train.pulse_choice import Comparison
from oasis_control.train.pulse_choice import PulseDraw
from oasis_control.train.pulse_choice import PulseOption
from oasis_control.train.pulse_choice import compare


def option(pwm: int, *travel: float) -> PulseOption:
    sign: int = 1 if pwm > 0 else -1
    return PulseOption(
        pwm,
        150_000_000,
        True,
        tuple(
            PulseDraw("same", i, -sign * 0.01, 0.0, sign * d, 0, True)
            for i, d in enumerate(travel)
        ),
    )


def choose(*args: PulseOption, weight: float = 0.5) -> Comparison:
    return compare(args, tail_fraction=0.375, tail_weight=weight, minimum_gain_m=0.0)


@pytest.mark.parametrize("sign", [-1, 1])
def test_pickup_and_tail(sign: int) -> None:
    risky: PulseOption = option(sign * 60, 0.01, 0.01, 0.01, 0.0)
    steady: PulseOption = option(sign * 50, 0.006, 0.006, 0.006, 0.006)
    assert choose(risky, steady, weight=0).selected == choose(risky, weight=0).selected
    result: Comparison = choose(risky, steady)
    assert result.selected == result.scores[1]
    assert result.scores[0].tail_error_m == pytest.approx(0.01 / 1.5)
    assert choose(option(sign, 0.0)).selected is None


def test_supported_rest_and_history() -> None:
    a: PulseOption = option(50, 0.008)
    row: PulseDraw = a.draws[0]
    assert choose().selected is None
    assert choose(replace(a, supported=False)).selected is None
    assert choose(replace(a, draws=(replace(row, recoverable=False),))).selected is None
    bad: PulseDraw = replace(row, history="reversal", coast_m=0.02)
    assert choose(replace(a, draws=(row, bad))).selected is None
    assert choose(replace(a, draws=(replace(row, start_m=0.0),))).selected is None
    shorter: PulseOption = replace(a, request_ns=100_000_000)
    assert choose(a, shorter).selected == choose(shorter).selected


def test_retain_pairs() -> None:
    a: PulseOption = option(50, 0.008, 0.009)
    b: PulseOption = replace(a, pwm=60, draws=a.draws[::-1])
    assert choose(b, a).selected == choose(a).selected
    for rows in (
        a.draws[:1],
        a.draws[:1] * 2,
        (a.draws[0], replace(a.draws[1], start_m=0.01)),
        (a.draws[0], replace(a.draws[1], powered_m=float("nan"))),
    ):
        with pytest.raises(ValueError):
            choose(a, replace(b, draws=rows))
    for invalid in (a, replace(b, pwm=0), replace(b, request_ns=-1)):
        with pytest.raises(ValueError):
            choose(a, invalid)
    with pytest.raises(ValueError):
        choose(a, weight=float("nan"))
