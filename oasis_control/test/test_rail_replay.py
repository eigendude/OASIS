# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Measured scan format, old OCR at zero, causal receipt and ADC timing."""
import math

import pytest

from oasis_control.train.rail_replay import Step
from oasis_control.train.rail_replay import decode
from oasis_control.train.rail_replay import fraction
from oasis_control.train.rail_replay import predict_taps


RAW: tuple[int, ...] = (
    1798512305,
    295778,
    1798512305,
    307167,
    4229469524,
    1320,
    3036,
    10,
    238,
    19259,
    9019,
    0,
    0,
    0,
    1164,
    1657,
    151,
    181,
    1164,
    2,
    0,
    275461,
)
T: int = 1798512305307167000
POLES: tuple[float, float] = (0.006, 0.006)


def test_confirmed() -> None:
    x = decode(RAW, T + 50)
    assert x.count == 59 and not x.reverse and x.bridge_ns == T
    assert not x.visible(T + 49) and x.visible(T + 50)
    assert not decode(RAW, None).visible(T + 500)
    assert x.green_ns[0] - x.blue_ns[0] == 1320000
    assert x.green_ns[-1] - x.blue_ns[0] == 1320000 + 9 * 104000
    assert x.blue_ns[0] == x.source_ns - 1128000
    assert fraction(x.count) == 60 / 256
    for n in (0, 1, 59, 254, 255):
        assert fraction(-n) == -fraction(n)
    assert fraction(0) == 0 and fraction(255) == 1
    for value in (-256, 256, True):
        with pytest.raises(ValueError):
            fraction(value)
    with pytest.raises(ValueError):
        decode(RAW, T - 1)

    def flags(word: int, timer: int) -> tuple[int, ...]:
        return RAW[:9] + (word, timer) + RAW[11:]

    assert decode(flags(0x033B, 0x033B), T).count == 0
    assert decode(flags(0x133B, 0x033B), T).reverse
    assert decode(flags(0x5B3B, 0x233B), T).count == -59
    assert decode(flags(0x633B, 0x033B), T).count == 255
    with pytest.raises(ValueError):
        decode(flags(0x4B3B, 0x233A), T)


def test_taps() -> None:
    scan = decode(RAW, T)
    start = scan.blue_ns[0] - 6000000
    for sign in (-1, 1):
        x = Step(start, sign * 59, 12.0)
        expected = 12 * 60 / 256
        assert x.average() == sign * expected
        a = predict_taps(scan, (x,), (0.01, 0.01), rise_s=POLES, fall_s=POLES)
        b = predict_taps(
            scan, (x, Step(T, 0, 12.0)), (0.01, 0.01), rise_s=POLES, fall_s=POLES
        )
        assert a == b
        times = scan.blue_ns if sign < 0 else scan.green_ns
        v = a.difference()
        assert v is not None
        assert (
            abs(
                v
                - sign
                * expected
                * sum(1 - math.exp(-(t - start) / 6000000) for t in times)
                / 10
            )
            <= 0.005
        )
        assert sum(a.blue if sign > 0 else a.green) == 0
    z = Step(start, 0, 12.0)
    y = predict_taps(
        scan, (z,), (0.01, 0.01), rise_s=POLES, fall_s=POLES, initial_v=(1.0, 0.0)
    )
    assert y.blue[0] == 37 and y.blue[-1] < 37 and sum(y.green) == 0
    assert (
        predict_taps(
            scan, (), (0.01, 0.01), rise_s=POLES, fall_s=POLES, initial_v=(11.0, 0.0)
        ).difference()
        is None
    )
    with pytest.raises(ValueError):
        predict_taps(scan, (z, z), (0.01, 0.01), rise_s=POLES, fall_s=POLES)
