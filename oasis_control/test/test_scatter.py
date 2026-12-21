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


def test_source_window() -> None:
    history: Scatter = Scatter(25)
    assert history.update(1, 59, (2.0, 12.0)) is None
    assert history.update(1, 59, (2.0, 12.0)) is None
    assert history.update(1.04, 59, (3.0, 12.0)) == pytest.approx((math.sqrt(0.5), 0))
    assert history.update(1.03, 0, (2.0, 12.0)) is None
    assert history.update(1.08, 59, (4.0, 12.0)) == pytest.approx((1, 0))
    assert history.update(1.12, 0, (0.0, 12.0)) is None
    assert history.update(1.24, 0, (0.0, 12.0)) is None
