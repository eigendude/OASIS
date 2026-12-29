################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

from typing import Any

import numpy as np
import pytest

from oasis_control.measurement.optical import Optical


@pytest.mark.parametrize("period", [33_000_000, 66_000_000])
def test_bracket_and_covariance(period: int) -> None:
    """The shortest complete bracket uses the actual irregular epochs."""
    fit: Optical = Optical(span_ns=260_000_000, capacity=12)
    row: dict[str, Any]
    for i in range(18):
        ns: int = 1_000_000_000 + i * period + (i % 3) * 1_000_000
        row = fit.observe(ns, 0.23 - i * 0.001, ns + (20 - i) * 2_000_000)
    assert row["n"] == (9 if period == 33_000_000 else 5)
    assert row["since_ns"] <= ns - 260_000_000 < fit.frames[1][0]
    t: np.ndarray = np.array([(n - ns) / 1e9 for n, _ in fit.frames])
    y: np.ndarray = np.array([x for _, x in fit.frames])
    design: np.ndarray = np.column_stack((np.ones_like(t), t, t * t / 2))
    x, residual, _, _ = np.linalg.lstsq(design, y, rcond=None)
    expected: np.ndarray = np.linalg.inv(design.T @ design) * residual[0] / (len(y) - 3)
    np.testing.assert_allclose(row["state"], x, atol=1e-12)
    np.testing.assert_allclose(row["cov"], expected.ravel())


def test_window_reset_and_capacity() -> None:
    """Never promote a repeated, stale or incomplete direct sequence."""
    with pytest.raises(ValueError):
        Optical(span_ns=-1)
    with pytest.raises(ValueError):
        Optical(capacity=4)
    small: Optical = Optical(span_ns=200_000_000)
    regular: Optical = Optical(span_ns=200_000_000, capacity=10)
    for i in range(1, 12):
        t: int = i * 25_000_000
        assert small.observe(t, 0.1, t)["quality"] == "startup"
        assert regular.observe(t, 0.1, t)["quality"] == (
            "startup" if i < 9 else "unresolved"
        )
    assert regular.observe(t, 0.1, t)["quality"] == "timing"
    assert regular.observe(t + 1, 0.1, t + 2)["n"] == 1
    assert regular.observe(t + 2, None, t + 3)["quality"] == "missing"
    assert regular.observe(t + 4, 0.1, t + 5)["n"] == 1
    assert regular.observe(t + 300_000_000, 0.1, t + 300_000_000)["n"] == 1
