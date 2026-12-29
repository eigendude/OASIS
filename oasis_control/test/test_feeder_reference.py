# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

from math import hypot
from math import sqrt

import pytest

from oasis_control.measurement.feeder_reference import Plateau
from oasis_control.measurement.feeder_reference import Slopes
from oasis_control.measurement.feeder_reference import Span
from oasis_control.measurement.feeder_reference import crossing
from oasis_control.measurement.feeder_reference import load_current
from oasis_control.measurement.feeder_reference import meter_span
from oasis_control.measurement.feeder_reference import reversal
from oasis_control.measurement.feeder_reference import two_wire_load


def fixed(x: float) -> Span:
    return Span(x, x)


def test_meter() -> None:
    a: Span = meter_span([0.200] * 100, 0.015, 3, 0.0001)
    assert a.low == pytest.approx(0.1967)
    assert a.high == pytest.approx(0.2033)
    b: Span = meter_span([-0.202, -0.200], 0.015, 3, 0.0001, 0.001)
    assert b.low == pytest.approx(-0.20633)
    assert b.high == pytest.approx(-0.1957)
    for readings in ([], [float("nan")], [float("inf")]):
        with pytest.raises(ValueError):
            meter_span(readings, 0.015, 3, 0.0001)
    with pytest.raises(ValueError):
        meter_span([0.2], 0.015, 3, -0.001)


@pytest.mark.parametrize("ratio", [1.0, 2.0])
@pytest.mark.parametrize("slope", [916.7, -916.7])
def test_reversal(ratio: float, slope: float) -> None:
    offset: float = -57.0
    noise: float = 22.0

    def level(i: float) -> Plateau:
        y: float = i * slope + offset
        return Plateau(fixed(i), fixed(y), fixed((y * y + noise * noise) * ratio**2))

    gains: Slopes = reversal(level(0.182), level(-0.206), level(0.0).square)
    assert gains.signed_per_amp.low == pytest.approx(slope)
    assert gains.offset_counts.high == pytest.approx(offset)
    assert gains.rms_per_amp.low == pytest.approx(abs(slope) * ratio)
    assert gains.rms_to_signed is not None
    assert gains.rms_to_signed.high == pytest.approx(ratio)
    with pytest.raises(ValueError):
        reversal(level(-0.2), level(0.2), fixed(10))
    with pytest.raises(ValueError):
        reversal(level(0.2), level(-0.2), fixed(1e9))


def test_unidentified() -> None:
    p: Plateau = Plateau(Span(0.18, 0.22), Span(-1, 1), Span(2, 5))
    n: Plateau = Plateau(Span(-0.22, -0.18), Span(-1, 1), Span(2, 5))
    g: Slopes = reversal(p, n, Span(1, 4))
    assert g.rms_to_signed is None
    assert g.rms_per_amp.low == 0
    with pytest.raises(ValueError):
        Span(2, 1)
    with pytest.raises(ValueError):
        Plateau(fixed(0.2), fixed(1), fixed(-2))


def test_threshold() -> None:
    b: float = -0.06373625
    s: float = 0.023331
    for h in (-1, -0.5, 0, 0.5, 1):
        x: float = crossing(0.175, h, b, s, 0.98)
        y: float = sqrt((0.98 * x) ** 2 + 2 * 0.98 * x * b * h + b * b + s * s)
        assert y == pytest.approx(0.175)
    assert crossing(0.175, 1, b, s, 1) == pytest.approx(0.237174, abs=0.00001)
    assert crossing(0.175, -1, b, s, 1) == pytest.approx(0.109701, abs=0.00001)
    assert crossing(hypot(b, s) / 2, 1, b, s, 1) == 0
    with pytest.raises(ValueError):
        crossing(0.175, 1.001, b, s, 1)
    with pytest.raises(ValueError):
        crossing(0.175, 0, b, s, float("nan"))


def test_southwire_load() -> None:
    r: Span = two_wire_load([22.2], [0.2], variation_ohm=0)
    assert r.low == pytest.approx(22 - 0.012 * 22.4 - 0.8)
    assert r.high == pytest.approx(22 + 0.012 * 22.4 + 0.8)
    i: Span = load_current([1.500], r, variation_v=0)
    assert i.low == pytest.approx(1.48 * (1 / r.high + 1 / 7.8e6))
    assert i.high == pytest.approx(1.52 * (1 / r.low + 1 / 7.8e6))
    assert i.low < 1.5 / 22 < i.high
    assert load_current([1.5, 1.4], r, variation_v=0.01).low < i.low
    with pytest.raises(ValueError):
        two_wire_load([0.1], [0.2], variation_ohm=0)
    with pytest.raises(ValueError):
        two_wire_load([401], [0.2], variation_ohm=0)
    with pytest.raises(ValueError):
        load_current([0.39], r, variation_v=0)
    with pytest.raises(ValueError):
        load_current([1.5], r, variation_v=-0.1)
