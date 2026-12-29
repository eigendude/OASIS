# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Electrical withdrawal and terminal applicability."""

import math
from dataclasses import replace

import pytest

from oasis_control.train.braking import Withdrawal
from oasis_control.train.braking import predict


ROW: Withdrawal = Withdrawal(0.15, 0.1, 0.3, 2.76, 0.15, -1, 0.25, 2.0)
SPAN: tuple[float, float] = (0.112, 0.304)


def test_braking() -> None:
    t: float = math.log(1.8) / 2
    d: float = (0.1 - 0.25 * t) / 2
    assert ROW.stop() == pytest.approx((d, t))
    assert replace(ROW, velocity_m_s=-0.1, voltage_v=-2.76).stop() == pytest.approx(
        (-d, t)
    )
    assert replace(ROW, velocity_m_s=0).stop() == (0, 0)
    for k in [0.0, 1e-14, 1e-8]:
        assert replace(ROW, damping_s_inv=k, mode="open").stop() == pytest.approx(
            (0.02, 0.4)
        )
    assert replace(ROW, damping_s_inv=0.00025).stop() == pytest.approx(
        (0.01999866676666, 0.399980001333)
    )


def test_joint() -> None:
    rows: tuple[Withdrawal, ...] = (
        ROW,
        replace(ROW, position_m=0.3),
        replace(ROW, velocity_m_s=0.11),
    )
    result = predict(rows, SPAN, 0.1)
    assert result.supported == (True, False, False)
    assert len(result.travel_m) == 3
    assert result.rest_m[1] - result.rest_m[0] == pytest.approx(0.15)
    assert result.duration_s[0] == result.duration_s[1] < result.duration_s[2]


def test_unsupported() -> None:
    for row in (
        replace(ROW, mode="gap"),
        replace(ROW, velocity_m_s=-0.1),
        replace(ROW, rolling_m_s2=0),
        replace(ROW, acceleration_m_s2=math.nan),
        replace(ROW, damping_s_inv=-1),
        replace(ROW, position_m=math.inf),
        replace(ROW, duration_s=0),
        replace(ROW, previous_sign=2),
    ):
        with pytest.raises(ValueError):
            row.stop()
    for other in [
        replace(ROW, mode="open"),
        replace(ROW, velocity_m_s=-0.1, voltage_v=-2.76),
    ]:
        with pytest.raises(ValueError):
            predict((ROW, other), SPAN, 0.2)
    for span in [(1.0, 0.0), (math.nan, 1.0)]:
        with pytest.raises(ValueError):
            predict((ROW,), span, 0.2)
    with pytest.raises(ValueError):
        predict((), SPAN, 0.2)
