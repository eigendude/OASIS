# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Synthetic localization independent of the integrated pixel formula."""

import numpy as np
import pytest

from oasis_control.measurement.luminance import localize
from oasis_control.measurement.luminance import profile


@pytest.mark.parametrize("blur", [0.32, 0.65, 1.35])
@pytest.mark.parametrize("contrast", [-110.0, 130.0])
@pytest.mark.parametrize("phase", [0.02, 0.29, 0.51, 0.83])
def test_edge(blur: float, contrast: float, phase: float) -> None:
    x = np.arange(23)
    sub = (np.arange(512) + 0.5) / 512 - 0.5
    t = x[:, None] + sub - 11 - phase
    y = 120 + contrast * np.mean(1 / (1 + np.exp(-t / blur)), axis=1)
    np.testing.assert_allclose(
        120 + contrast * profile(x, 11 + phase, blur), y, atol=0.0001
    )
    y = np.rint(y)
    y[5] += 43
    loc = localize(y, 1.0)
    assert abs(loc.edge_px - 11 - phase) < 0.06
    assert loc.weights[5] < 0.05
    assert np.linalg.eigvalsh(loc.covariance).min() > 0
    assert loc.scale_px == pytest.approx(blur, abs=0.06)


def test_invalid() -> None:
    for y in (np.zeros(12), np.arange(8), np.full(32, np.nan), np.zeros((2, 20))):
        with pytest.raises(ValueError):
            localize(y, 1.0)
    with pytest.raises(ValueError):
        profile(np.zeros(2), 0, 0)
