################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check exposure brackets independently of any motion request."""

import math

import pytest

from oasis_control.measurement.crossing import Crossing
from oasis_control.measurement.crossing import crossing


def test_physical_crossing() -> None:
    edge: Crossing | None = crossing((2.0, 30.0), (2.4, -10.0))
    assert edge and edge.stamp == pytest.approx(2.3)
    assert edge.radius == pytest.approx(0.036)
    # Retain slow passages even when their time is poorly resolved
    slow: Crossing | None = crossing((2.0, 3.0), (2.5, -3.0))
    assert slow and slow.stamp == 2.25 and slow.radius > 0.05
    for after in ((2.1, 3.0), (2.2, -2.0), (2.0, -9.0), (3.1, -9.0), (2.1, math.nan)):
        assert crossing((2.0, 4.0), after) is None
