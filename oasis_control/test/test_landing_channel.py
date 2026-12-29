################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.landing_channel import ContactPrediction
from oasis_control.measurement.landing_channel import likelihood
from oasis_control.train.optimal_return import evaluate


def contact() -> ContactPrediction:
    return ContactPrediction(
        "desk/17/123", 123, np.array([-0.001, 0.001]), 0.0001, np.array([0.003])
    )


def test_correlation_preserves_differential_information():
    x = contact()
    first = replace(x, key="desk/17/120", exposure_ns=120, position_m=np.zeros(2))
    shared = likelihood(
        x, ((first, 0.002, 121),), np.array([0.002]), 124, 124, np.ones(2)
    )
    free = likelihood(x, (), np.array([0.0]), 124, 124, np.ones(2))
    np.testing.assert_allclose(shared, [[0, 1, 0], [0, 0, 1]], atol=1e-10)
    assert 0.5 < free[0, 1] < 0.7
    np.testing.assert_allclose(shared.sum(axis=1), 1)


def test_duplicate_and_unresolved_scale():
    x = contact()
    for y in (
        x,
        replace(x, key="a", independent_sd_m=0),
        replace(x, key="a", exposure_ns=125),
    ):
        with pytest.raises(ValueError):
            likelihood(x, ((y, 0.0, 123),), np.array([0.0]), 124, 124, np.ones(2))


@pytest.mark.parametrize("at", [None, 125])
def test_absent_deadline_has_no_value(at):
    y = likelihood(contact(), (), np.array([0.0]), at, 124, np.ones(2))
    np.testing.assert_array_equal(y, [[1, 0, 0], [1, 0, 0]])
    loss = np.array([[2.0, 0.0, 1.0], [2.0, 1.0, 0.0]])
    d = evaluate(loss, loss, np.ones(2), y)
    assert d.evsi == 0 and d.change == 0 and d.arrival == 0


def test_forecast_value_requires_a_choice():
    x = replace(contact(), common_m=np.zeros(0))
    y = likelihood(x, (), np.array([0.0]), 124, 124, np.full(2, 0.75))
    loss = np.array([[2.0, 0.0, 1.0], [2.0, 1.0, 0.0]])
    for n in (2, 3):
        d = evaluate(loss[:, :n], loss[:, :n], np.ones(2), y)
        assert d.arrival == 0.75 and d.sd_gain_m > 0
        if n == 2:
            assert d.evsi == 0 and d.change == 0
        else:
            assert d.evsi == pytest.approx(0.375)
            assert d.change == pytest.approx(0.5)


def test_invalid_domain():
    x = contact()
    for e in (np.array([1.0, 0.0]), np.array([np.nan])):
        with pytest.raises(ValueError):
            likelihood(x, (), e, 124, 124, np.ones(2))
    with pytest.raises(ValueError):
        likelihood(x, (), np.array([]), 122, 124, np.ones(2))


def test_late_parent_has_no_place_in_earlier_posterior():
    x = contact()
    y = replace(x, key="station/4/120", exposure_ns=120)
    with pytest.raises(ValueError):
        likelihood(x, ((y, 0.0, 125),), np.array([0.0]), 124, 124, np.ones(2))
