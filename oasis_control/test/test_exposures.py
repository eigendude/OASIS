################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Preserve epoch identity, missing exposures and correlated uncertainty."""
import numpy as np
import pytest

from oasis_control.measurement.exposures import ExposureSequence
from oasis_control.measurement.exposures import decay


def test_pair_by_physical_exposure() -> None:
    t: int = 1798512305327686478
    a = ExposureSequence("one", (t - 1, t, t + 2, t + 3), (8, 9, 11, 12))
    assert a.subset() == (0, 1, 2, 3)
    assert a.subset(0) == (0, 3)
    assert a.subset(1) == (1, 2)
    np.testing.assert_allclose(a.elapsed(t), [-1e-9, 0.0, 2e-9, 3e-9], atol=1e-20)
    with pytest.raises(ValueError):
        a.subset(2)


def test_irregular_error_memory() -> None:
    a = ExposureSequence("one", (0, 30000000, 79000000), (0, 1, 2))
    s = np.array([0.2, 0.3, 0.4])
    c = a.noise(s, 0.5, 0.05)
    u, v = decay(np.diff(a.elapsed(0)), 0.05)
    np.testing.assert_allclose(
        c, np.diag(s**2) + 0.25 * np.array([[1, u, u * v], [u, 1, v], [u * v, v, 1]])
    )
    assert np.linalg.eigvalsh(c).min() > 0
    # Drop the middle update. The two transitions and their innovations
    # must compose to the transition on the retained interval.
    assert (1 - u * u) * v * v + 1 - v * v == pytest.approx(1 - (c[0, 2] / 0.25) ** 2)
    keep = list(a.subset(0))
    b = ExposureSequence("one", (0, 79000000), (0, 2))
    np.testing.assert_allclose(b.noise(s[keep], 0.5, 0.05), c[np.ix_(keep, keep)])


def test_reject_ambiguous_order_and_bad_noise() -> None:
    for ns, seq in [
        ((1, 1), (0, 1)),
        ((1, 2), (1, 1)),
        ((2, 1), (0, 1)),
        ((1, 2), (0,)),
        ((), ()),
    ]:
        with pytest.raises(ValueError):
            ExposureSequence("one", ns, seq)
    with pytest.raises(ValueError):
        ExposureSequence("", (2,), (0,))
    a = ExposureSequence("test", (1,), (2,))
    for sd, amp, tau in [
        (0.0, 0.0, 1.0),
        (1.0, -1.0, 1.0),
        (1.0, 1.0, 0.0),
        (np.nan, 0.0, 1.0),
    ]:
        with pytest.raises(ValueError):
            a.noise(np.array([sd]), amp, tau)
    with pytest.raises(ValueError):
        decay(np.array([-1.0]), 1.0)


def test_controller_and_smoother_share_source_masks() -> None:
    from oasis_control.train.approach import source_masks

    for seed in range(20):
        rng = np.random.default_rng(seed)
        seq = tuple(np.cumsum(rng.integers(1, 4, 71)).tolist())
        track = ExposureSequence("matched", tuple(range(len(seq))), seq)
        assert source_masks(seq) == {
            "full": track.subset(),
            "even": track.subset(0),
            "odd": track.subset(1),
        }
