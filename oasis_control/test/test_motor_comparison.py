# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline bipolar scale and motor comparison regression tests."""
from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.motor_cohort import Scales
from oasis_control.measurement.motor_cohort import Start
from oasis_control.measurement.motor_cohort import compare_starts
from oasis_control.measurement.motor_reference import Plateau
from oasis_control.measurement.motor_reference import contrast
from oasis_control.measurement.motor_reference import reversal
from oasis_control.measurement.motor_reference import trip_equivalent_a


@pytest.mark.parametrize("b", [-58.5, 2.7])
@pytest.mark.parametrize("scale", [1.0, 2.0])
@pytest.mark.parametrize("orientation", [-1, 1])
def test_reference(b: float, scale: float, orientation: int) -> None:
    """Distinguish both formats even with sensor offset and polarity."""

    def block(i: float) -> Plateau:
        s = b + orientation * 921 * i
        return Plateau(s, scale**2 * (s * s + 22**2))

    result = contrast(block(-0.2), block(0), block(0.2), block(0), 0.2, 0.0033)
    assert result.orientation == orientation
    assert result.sensitivity_bounds[0] < 921 < result.sensitivity_bounds[1]
    assert result.sensitivity_per_a == pytest.approx(921)
    assert result.rms_to_signed == pytest.approx(scale)
    assert result.odd_energy_residual == pytest.approx(0, abs=1e-9)
    assert result.signed_midpoint_error == pytest.approx(0)
    bad = contrast(block(-0.19), block(0), block(0.2), block(0), 0.2, 0.0033)
    assert abs(bad.odd_energy_residual) > 1 and abs(bad.signed_midpoint_error) > 1


def test_degenerate() -> None:
    """No gain information at zero. A large zero may already cross."""
    z = Plateau(0, 5)
    with pytest.raises(ValueError):
        contrast(z, z, z, z, 0.2, 0.003)
    with pytest.raises(ValueError):
        trip_equivalent_a(0.05, 1, -0.064, 0.02, 1)
    with pytest.raises(ValueError):
        Plateau(1, -1)
    for h in (-1.0, 0.0, 0.5, 1.0):
        a = trip_equivalent_a(0.175, h, -0.064, 0.023, 0.98)
        assert (
            0.98 * a
        ) ** 2 - 2 * 0.98 * 0.064 * h * a + 0.064**2 + 0.023**2 == pytest.approx(
            0.175**2
        )


ROWS = tuple(
    Start(
        str(j),
        str(j // 4),
        (-1) ** (j % 2),
        str(j // 4),
        str(j % 2),
        0,
        "block",
        "discovery",
    )
    for j in range(8)
)
Y = np.array([0.31, 0.24, 0.32, 0.25, 0.28, 0.22, 0.29, 0.23])
VAR = np.eye(8) * 0.0001
GRID = (Scales(0.04, 0.01, 0.01, 0.003, 0.005), Scales(0.01, 0.03, 0.02, 0.002, 0.01))


def test_pooling() -> None:
    """Integration is invariant to row order and includes between-grid variance."""
    args = ((0.25, 0.0, 0.0), (0.1, 0.05, 0.01))
    p = compare_starts(ROWS, Y, VAR, *args, GRID)
    q = compare_starts(ROWS[::-1], Y[::-1], VAR, *args, GRID)
    np.testing.assert_allclose(q.mean, p.mean, atol=1e-12)
    assert np.linalg.eigvalsh(p.covariance)[0] > 0
    assert np.linalg.matrix_rank(p.component_fisher) == 4
    assert p.probabilities.sum() == pytest.approx(1.0)
    assert (p.contrast("0", 1) - p.contrast("1", 1)) @ p.mean > 0
    assert (p.contrast("0", 1) - p.contrast("0", -1)) @ p.mean > 0
    separate = [compare_starts(ROWS, Y, VAR, *args, (g,)) for g in GRID]
    second = sum(
        w * (s.covariance + np.outer(s.mean, s.mean))
        for w, s in zip(p.probabilities, separate)
    )
    np.testing.assert_allclose(
        p.covariance + np.outer(p.mean, p.mean), second, atol=1e-12
    )


def test_calibration() -> None:
    """An added common calibration uncertainty persists after averaging."""
    g = (Scales(0, 0, 0, 0, 0),)
    sd = (1.0, 0.1, 0.1)
    for shared in (0.0, 0.001):
        p = compare_starts(ROWS, Y, VAR + shared, (0.0, 0.0, 0.0), sd, g)
        assert p.covariance[0, 0] == pytest.approx(1 / (1 + 1 / (0.0001 / 8 + shared)))
    for row in [
        ROWS[1],
        replace(ROWS[0], partition="holdout"),
        replace(ROWS[0], stratum="other"),
    ]:
        with pytest.raises(ValueError):
            compare_starts((row,) + ROWS[1:], Y, VAR, (0.0, 0.0, 0.0), sd, g)
    for M in [-VAR, np.zeros_like(VAR), VAR[:2]]:
        with pytest.raises(ValueError):
            compare_starts(ROWS, Y, M, (0.0, 0.0, 0.0), sd, g)


@pytest.mark.parametrize("k", [1.0, 2.0])
def test_asymmetric_reversal(k: float) -> None:
    """One energy can decrease. Unequal levels and local drift are allowed."""

    def sample(b: float, x: float) -> Plateau:
        return Plateau(b + 910 * x, k * k * ((b + 910 * x) ** 2 + 480))

    cells = (sample(-60, 0.067), sample(-60, 0), sample(-57, -0.059), sample(-57, 0))
    assert cells[0].mean_square_rms_codes < cells[1].mean_square_rms_codes
    r = reversal(*cells, 0.067, -0.059)
    assert r.rms_to_signed == pytest.approx(k)
    assert r.energy_residuals == pytest.approx((0, 0), abs=1e-9)
    assert r.signed_slopes_per_a == pytest.approx((910, 910))
    biased = reversal(*cells, 0.070, -0.054)
    assert biased.rms_to_signed == r.rms_to_signed
    assert biased.sensitivity_per_a != r.sensitivity_per_a
    with pytest.raises(ValueError):
        reversal(*cells, 0.06, 0.06)
    with pytest.raises(ValueError):
        reversal(cells[1], cells[1], cells[2], cells[3], 0.07, -0.065)
