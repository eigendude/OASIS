# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Joint effects, strict correction benefit and tail accounting."""

import math

import pytest

from oasis_control.train.terminal import Comparison
from oasis_control.train.terminal import compare
from oasis_control.train.terminal import relative_variance


def test_relative() -> None:
    assert relative_variance(4, 4, 4) == 0
    assert relative_variance(4, 4, -4) == 16
    assert relative_variance(4, 0, 0) == 4
    assert relative_variance(5, 8, 4) == 5
    for x in (math.nan, math.inf, -3, 3):
        with pytest.raises(ValueError):
            relative_variance(1, 4, x)
    with pytest.raises(ValueError):
        relative_variance(-1, 1, 0)


def test_one_offset_per_distribution() -> None:
    r: Comparison = compare((0.01, -0.01), (0.002, -0.002), 0.1)
    assert r.gain_m2 == pytest.approx(0.01**2 - 0.002**2)
    assert r.rms_m == pytest.approx(0.002)
    assert r.tail_m == 0.002
    assert compare((0.01,), (-0.006,), 0.0021).gain_m2 < 0
    assert compare((-0.01,), (0.006,), 0.0019).gain_m2 > 0
    assert compare((0.02,), (0.02,), 0.01).gain_m2 == 0
    assert compare((0.0,) * 20, (0.001,) * 19 + (-0.04,), 0).tail_m == 0.001


def test_refuse() -> None:
    with pytest.raises(ValueError):
        compare((0.0,), (), 0.001)
    for x in (math.nan, math.inf, -0.001):
        with pytest.raises(ValueError):
            compare((0.0,), (0.1,), x)
    with pytest.raises(ValueError):
        compare((0.0,), (math.nan,), 0)
