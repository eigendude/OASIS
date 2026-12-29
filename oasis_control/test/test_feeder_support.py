# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Check the signal model with synthetic synchronous samples."""
import numpy as np
import pytest

from oasis_control.measurement.feeder import Feeder
from oasis_control.measurement.feeder_support import Aperture
from oasis_control.measurement.feeder_support import drift_contrast
from oasis_control.measurement.feeder_support import observe


@pytest.mark.parametrize("sign", [-1, 1])
def test_power(sign: int) -> None:
    """Offset power follows mean sensed voltage, even for zero true power."""
    q = Feeder(0.98, -0.064, 0.021)
    i = sign * np.array([0.1, 0.1, 0.0, 0.0])
    v = np.array([0.0, 0.0, 12.0, 12.0])
    x: Aperture = observe(q, i, v, sample_count=4, span_a=30.0)
    assert x.node_w == 0
    assert x.indicated_w == pytest.approx(-0.064 * 6)
    assert x.indicated_rms_a**2 == pytest.approx(
        0.98**2 * 0.005 - 2 * 0.98 * 0.064 * sign * 0.05 + 0.064**2 + 0.021**2
    )
    assert x.rms_a == pytest.approx(0.005**0.5)
    for bad in [i[:3], i * 400, i * np.nan]:
        with pytest.raises(ValueError):
            observe(q, bad, v, sample_count=4, span_a=30.0)


def test_step() -> None:
    """Retain covariance and exact epochs across unevenly spaced windows."""
    t: int = 1798512305279026187
    means = (-58.0, 7.0, -54.0)
    x = drift_contrast((t, t + 3, t + 12), means, np.eye(3) + 10.0)
    assert x.shift == pytest.approx(64.0)
    assert x.sd == pytest.approx((1 + 0.75**2 + 0.25**2) ** 0.5)
    assert x.restoration == 4.0
    assert x.restoration_sd == pytest.approx(2.0**0.5)
    with pytest.raises(ValueError):
        drift_contrast((t, t + 1, t + 1), means, np.eye(3))
    with pytest.raises(ValueError):
        drift_contrast((t, t + 1, t + 2), means, -np.eye(3))
