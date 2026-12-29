# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Physical support and causal propagation without a frame-rate assumption."""
import numpy as np
import pytest

from oasis_control.train.approach import Exposure
from oasis_control.train.approach import estimate
from oasis_control.train.approach import support


START: int = 1_798_512_305_279_026_187


def schedule(step: int) -> tuple[Exposure, ...]:
    return tuple(
        Exposure(START + i * step, START + i * step + 100_000_000) for i in range(20)
    )


def test_elapsed() -> None:
    slow = schedule(66_666_667)
    fast = schedule(33_333_334)
    for rows, n in [(slow, 5), (fast, 9)]:
        now = rows[11].available_ns
        idx = support(rows, now, span_ns=266_666_666)
        assert len(idx) == n and idx[-1] == 11
        assert not support(rows, rows[2].available_ns)
        assert not support(rows, rows[-1].source_ns + 200_000_001)
        assert not support(rows, rows[5].available_ns, span_ns=500_000_000)
        assert not support(rows[:5] + rows[-2:], rows[-1].available_ns)
        with pytest.raises(ValueError):
            support(rows[:5] + rows[4:6], now)


def test_propagate() -> None:
    rows = schedule(33_333_334)
    now = rows[12].available_ns
    at = now + 12_345_000
    t = np.array([(r.source_ns - at) * 1e-9 for r in rows])
    y = 0.164 + 0.09 * t - 0.15 * t * t
    y[13:] = np.nan
    z = estimate(rows, y, now, at, 0.00018, count=9, shared_sd_m=0.001)
    assert z is not None and z.source_ns[-1] == rows[12].source_ns
    assert np.allclose(z.state, [0.164, 0.09, -0.3])
    assert z.covariance[0, 0] > 0.001**2
    both = np.column_stack((y, -y))
    p = estimate(
        rows,
        both,
        now,
        at,
        0.00018,
        reference_m=both,
        reference_state=np.column_stack((z.state, -z.state)),
        residual_covariance=np.eye(3),
    )
    assert p is not None and np.allclose(p.state[:, 1], -z.state)
    assert np.linalg.eigvalsh(p.covariance).min() >= 0


def test_irregular() -> None:
    rows = tuple(
        Exposure(START + i * 10**6, START + (i + 86) * 10**6)
        for i in [0, 36, 68, 102, 169, 204, 238, 270]
    )
    assert len(support(rows, rows[-1].available_ns, span_ns=260_000_000)) == 8
    now = rows[-1].available_ns
    with pytest.raises(ValueError):
        estimate(rows, np.zeros(8), now, now, 0.0001, reference_m=np.zeros(8))
    with pytest.raises(ValueError):
        estimate(rows, np.zeros(8), now, now - 1, 0.0001)
    with pytest.raises(ValueError):
        estimate(
            rows,
            np.zeros(8),
            now,
            now,
            0.0001,
            reference_m=np.zeros(8),
            reference_state=np.zeros(3),
            residual_covariance=-np.eye(3),
        )
    assert estimate(rows[:4], np.zeros(4), now, now, 0.0001) is None


def test_source_parity_survives_loss() -> None:
    from oasis_control.train.approach import source_masks

    result = source_masks((101, 102, 104, 107, 110, 111))
    assert result == {"full": (0, 1, 2, 3, 4, 5), "even": (1, 2, 4), "odd": (0, 3, 5)}
    for ids in [(), (1, 1), (4, 2), (1, -2), (True, 3)]:
        with pytest.raises(ValueError):
            source_masks(ids)
