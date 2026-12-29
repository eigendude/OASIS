# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Cross-check phase propagation against individual rectangular steps."""

import math

import pytest

from oasis_control.measurement.carrier import Carrier


@pytest.mark.parametrize("width", [0, 4000, 240000, 1020000, 1024000])
@pytest.mark.parametrize("phase", [0, 8765, 239999, 240000, 994000])
def test_irregular(width: int, phase: int) -> None:
    c: Carrier = Carrier(1024000, width, phase, 12.14, 0.00577)
    x: float = 0.74
    total: float = 0.0
    t: int = 0
    for end in (1, 10001, 104000, 1024000, 5200017, 151202583):
        while t < end:
            p: int = (t + phase) % c.period_ns
            level: float = c.high_v if p < width else 0.0
            dt: int = min(end - t, (width if p < width else c.period_ns) - p)
            x = level + (x - level) * math.exp(-dt * 1e-9 / c.tau_s)
            total += level * dt
            t += dt
        assert c.mean_input(t) == pytest.approx(total / t, abs=1e-11)
        assert c.voltage(0.74, t) == pytest.approx(x, abs=1e-11)


def test_phase_average_equals_duty_step() -> None:
    y: list[float] = [
        Carrier(1024000, 240000, phase, 12.0, 0.00577).voltage(0, 9000000)
        for phase in range(0, 1024000, 4000)
    ]
    assert sum(y) / len(y) == pytest.approx(
        12.0 * (60 / 256) * (1 - math.exp(-0.009 / 0.00577)), abs=1e-12
    )
    assert max(y) - min(y) > 0.2


def test_reject() -> None:
    with pytest.raises(ValueError):
        Carrier(40, 41, 0, 1, 1)
    with pytest.raises(ValueError):
        Carrier(40, 20, 40, 1, 1)
    with pytest.raises(ValueError):
        Carrier(40, 20, 0, 1, math.nan)
    c: Carrier = Carrier(40, 20, 0, 1, 1)
    with pytest.raises(ValueError):
        c.voltage(0, -1)
    with pytest.raises(ValueError):
        c.mean_input(0)
