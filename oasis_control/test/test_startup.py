# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Independent derivative and limiting cases of the switching reference."""

import numpy as np
import pytest

from oasis_control.measurement.startup import reference


@pytest.mark.parametrize("rise", [0.01, 0.05, 0.1])
@pytest.mark.parametrize("gap", [None, (0.035, 0.065), (0.02, 0.18), (0.10, 0.12)])
def test_derivative(rise: float, gap: tuple[float, float] | None) -> None:
    t = np.arange(-0.0095, 0.35, 0.001)

    def path(x: np.ndarray) -> np.ndarray:
        return reference(
            x,
            0.15,
            0.012,
            2.5,
            20,
            0.45,
            3,
            deficit_fraction=0.8,
            rise_s=rise,
            outage=gap,
        )

    state = path(t)
    hat = (path(t + 1e-7) - path(t - 1e-7)) / 2e-7
    np.testing.assert_allclose(hat[:, :2], state[:, 1:], atol=1e-7)
    assert np.all(state[t < 0.012] == 0)
    assert np.all(np.diff(state[:, 0]) >= -1e-14)
    assert np.all(state[-1, 1:] == 0)


def test_broadcast_and_stop() -> None:
    t = np.array([0.0, 0.1, 0.15, 0.65, 5.0])
    y = reference(t, 0.15, np.array([0.0, 0.15, 0.2])[:, None], 1, 2, 0.45, 3)
    assert y.shape == (3, 5, 3)
    assert np.all(y[1:] == 0)
    assert y[0, 0, 2] == 1
    speed = (1 - np.exp(-0.3)) / 2
    np.testing.assert_allclose(y[0, 2], [(0.15 - speed) / 2, speed, -0.45 - 3 * speed])
    assert np.array_equal(y[0, 3], y[0, 4])
    assert reference(0, 1, 0, 3, 1, 0.3, 3, deficit_fraction=1)[2] == 0
    assert np.all(reference(t, 0.15, 0, 1, 2, 0.45, 3, outage=(0.0, 0.15)) == 0)


def test_invalid() -> None:
    for z in (np.nan, -1, np.inf):
        with pytest.raises(ValueError):
            reference(0.1, z, 0, 1, 2, 0.45, 3)
        with pytest.raises(ValueError):
            reference(0.1, 0.15, 0, 1, 2, 0.45, 3, deficit_fraction=z)
    with pytest.raises(ValueError):
        reference(0.1, 0.15, 0, 1, 2, 0.45, 3, outage=(0.2, 0.1))
