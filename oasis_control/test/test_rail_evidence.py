################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Voltage uncertainty, raw snapshot support and motion regression."""

from __future__ import annotations

from dataclasses import replace

import pytest

from oasis_control.measurement.uno import Conversion
from oasis_control.train.observations import Rail
from oasis_control.train.programmed import Batch
from oasis_control.train.programmed import RailJoin

from .test_programmed import ADC
from .test_programmed import RAW
from .test_programmed import STAMP


@pytest.mark.parametrize("timer_first", [True, False])
def test_influence_bound_on_real_snapshot(timer_first: bool) -> None:
    join: RailJoin = RailJoin()
    green: float = ADC.volts / (RAW[15] / RAW[7])
    conversion: Conversion = Conversion(0.0135, green, None, None, 0.02, None)
    batch: Batch = replace(ADC, conversion=conversion)
    if timer_first:
        assert join.snapshot(RAW) is None
        rail: Rail | None = join.analog(STAMP, batch)
    else:
        assert join.analog(STAMP, batch) is None
        rail = join.snapshot(RAW)
    assert rail is not None and rail.uncertainty is not None
    # Ten ADC conversions spanning codes 132..159, mean 144.9
    assert rail.influence_v == pytest.approx((159 - 144.9) * green / 9)
