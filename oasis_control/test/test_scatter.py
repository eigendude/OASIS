################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math

import pytest

from oasis_control.measurement.scatter import Scatter
from oasis_control.measurement.scatter import motor_label


def test_source_window() -> None:
    history: Scatter = Scatter(25)
    assert history.update(1, 59, (2.0, 12.0)) is None
    assert history.update(1, 59, (2.0, 12.0)) is None
    assert history.update(1.04, 59, (3.0, 12.0)) == pytest.approx((math.sqrt(0.5), 0))
    assert history.update(1.03, 0, (2.0, 12.0)) is None
    assert history.update(1.08, 59, (4.0, 12.0)) == pytest.approx((1, 0))
    assert history.update(1.12, 0, (0.0, 12.0)) is None
    assert history.update(1.24, 0, (0.0, 12.0)) is None
    assert motor_label(None) == ""
    assert motor_label(0.0203) == "±20 mV"
    assert motor_label(0.0001) == "±<1 mV"


def test_motor_display_settles_without_flashing() -> None:
    from oasis_control.measurement.scatter import MotorDisplay

    display: MotorDisplay = MotorDisplay()
    assert display.update(1, None) == ""
    assert display.update(1.04, 0.018) is None
    assert display.update(1.08, 0.019) is None
    assert display.update(1.12, 0.020) == "±20 mV"
    # A first sample at a new setting cannot produce an SD. The next
    # supported refresh replaces the previous one without a blank flash
    assert display.update(1.16, None) is None
    assert display.update(1.20, 0.004) is None
    assert display.update(1.24, 0.008) is None
    assert display.update(1.28, 0.009) is None
    assert display.update(1.50, 0.010) == "±10 mV"
    assert display.update(1.48, 0.1) is None
    assert display.update(1.55, None) is None
    assert display.update(1.92, None) == ""
    assert display.update(2.0, float("nan")) is None
    assert display.update(2.50, 0.0) is None
    assert display.update(2.54, 0.0) is None
    assert display.update(2.58, 0.0) == "±0 mV"


def test_skip_gap_at_refresh_boundary() -> None:
    from oasis_control.measurement.scatter import MotorDisplay

    display = MotorDisplay()
    for stamp in (1.0, 1.04, 1.08):
        display.update(stamp, 0.003)
    assert display.update(1.42, None) is None
    assert display.update(1.46, 0.005) is None
    assert display.update(1.50, 0.005) is None
    assert display.update(1.54, 0.005) == "±5 mV"


def test_scaled_finite_spread() -> None:
    """A finite sample SD must survive squaring near float limits."""
    history: Scatter = Scatter(25)
    assert history.update(1, 59, (-1e-180, -1e180)) is None
    result: tuple[float, ...] | None = history.update(1.04, 59, (1e-180, 1e180))
    assert result is not None
    assert result[0] == pytest.approx(math.sqrt(2) * 1e-180, rel=1e-14, abs=0)
    assert result[1] == pytest.approx(math.sqrt(2) * 1e180)
