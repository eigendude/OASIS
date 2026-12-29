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

import numpy as np
import pytest

from oasis_control.measurement.hypotheses import Components
from oasis_control.measurement.hypotheses import Fix
from oasis_control.measurement.hypotheses import Forecast
from oasis_control.measurement.hypotheses import replay
from oasis_control.measurement.hypotheses import visible


NS: int = 1_000_000_000


def prior() -> Components:
    return Components(
        np.array([0.5, 0.5]),
        np.array([[0.0, -1.0], [0.0, 1.0]]),
        np.tile(np.diag([0.01, 0.04]), (2, 1, 1)),
    )


def straight(start: int, end: int) -> Forecast:
    f: np.ndarray = np.array([[1.0, (end - start) / NS], [0.0, 1.0]])
    return Forecast(np.tile(f, (2, 1, 1)), np.zeros((2, 2)), np.zeros((2, 2, 2)))


def test_late_correction() -> None:
    """The prior is a mixture, and the correction belongs at exposure."""
    row: Fix = Fix("a", NS, 2 * NS, 1.1, 0.05)
    pre, _ = replay(prior(), 0, 2 * NS - 1, [row], straight)
    np.testing.assert_allclose(pre.moments()[1], [[4.17, 2.08], [2.08, 1.04]])
    now, trace = replay(prior(), 0, 2 * NS, [row], straight)
    assert len(trace) == 1
    assert now.mass[1] > 0.999
    np.testing.assert_allclose(trace[0].variance, [0.1, 0.1])
    np.testing.assert_allclose(trace[0].cross[1], [[0.01, 0], [0.04, 0.04]])
    np.testing.assert_allclose(trace[0].posterior.mean[1], [1.05, 1.04])
    np.testing.assert_allclose(now.mean[1], [2.09, 1.04])
    np.testing.assert_allclose(pre.mass, [0.5, 0.5])


def test_revisable_identity() -> None:
    """Withdraw the early exposure after its rival. Preserve the earlier view."""
    a: Fix = Fix("a", NS, NS, -1.0, 0.05, True)
    b: Fix = Fix("b", NS + 1, NS + 1, 1.0, 0.05)
    final: Fix = Fix("a", NS, 2 * NS, 0.9, 0.05)
    miss: Fix = Fix("a", NS, 3 * NS, None, 0)
    history: list[Fix] = [a, b, final, miss]
    assert visible(history, NS, exact=True) == []
    assert visible(history, NS + 1) == [a, b]
    assert visible(history, 2 * NS) == [final, b]
    assert visible(history, 3 * NS) == [b]
    for time, expected in [(2 * NS, [b, final]), (3 * NS, [b])]:
        actual, _ = replay(prior(), 0, time, history, straight)
        direct, _ = replay(prior(), 0, time, expected, straight)
        np.testing.assert_array_equal(actual.mean, direct.mean)
        np.testing.assert_array_equal(actual.mass, direct.mass)
        np.testing.assert_array_equal(actual.covariance, direct.covariance)


def test_refuse_bad_inputs() -> None:
    for fix in [Fix("a", 2, 1, 0, 1), Fix("a", 1, 2, 0, 0)]:
        with pytest.raises(ValueError):
            replay(prior(), 0, 3, [fix], straight)
    with pytest.raises(ValueError):
        replay(prior(), 0, 3, [Fix("a", 1, 3, 0, 1), Fix("b", 1, 2, 0, 1)], straight)
    state: Components = prior()
    state.covariance[0, 0, 0] = -1
    with pytest.raises(ValueError):
        replay(state, 0, 1, [], straight)
