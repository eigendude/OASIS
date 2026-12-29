# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline metrology, switching and decision-time tests."""
from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.feeder import Feeder
from oasis_control.measurement.feeder import decode_rms
from oasis_control.measurement.feeder import window_moments
from oasis_control.measurement.feeder_rms import branch_rms
from oasis_control.measurement.feeder_rms import decode_pair
from oasis_control.measurement.feeder_rms import possible_rms
from oasis_control.train.current_replay import Case
from oasis_control.train.current_replay import Drive
from oasis_control.train.current_replay import Pair
from oasis_control.train.current_replay import State
from oasis_control.train.current_replay import advance
from oasis_control.train.current_replay import forecast
from oasis_control.train.current_replay import predict


SENSOR: Feeder = Feeder(1.0, -0.064, 0.023)
BASE: Case = Case(
    Drive(15.0, 2.0, 0.04, 11.0, 28.0, 1.3, 1.5, 2.0, 120.0),
    (SENSOR, Feeder(1.0, 0.003, 0.024)),
    0.5,
    0,
    0.75,
    0.8,
    0.25,
    0.96,
)
PAIR: Pair = Pair(
    55_000_000, 69_000_000, 23_031_250, 55_000_000, (0.375, 0.126), (0.023, 0.013)
)


def test_words() -> None:
    """The two register scales have distinct high-bit treatment."""
    assert decode_rms(350, 30, 15) == pytest.approx(0.38131713867)
    assert decode_rms(350, 30, 16) == pytest.approx(0.190658569335)
    assert decode_rms(32768, 30, 16) == pytest.approx(17.85)
    with pytest.raises(ValueError):
        decode_rms(32768, 30, 15)
    with pytest.raises(ValueError):
        decode_rms(65536, 30, 16)


def test_vector_scalar_agreement() -> None:
    """Cross-check the vector observation and the scalar prefix kernel."""
    for code in (0, 1, 123, 350, 32767):
        assert decode_pair(code, 35.7) == pytest.approx(
            tuple(decode_rms(code, 30, k) for k in (15, 16))
        )
    for x in (-0.2, -0.09, 0.02, 0.19):
        y: float = SENSOR.rms(x, x * x)
        assert float(branch_rms(x, x * x, 1.0, -0.064, 0.023)) == pytest.approx(y)
        r: np.ndarray = possible_rms(y, float(np.sign(x)), 1.0, -0.064, 0.023)
        np.testing.assert_allclose(
            r[np.isfinite(r)], SENSOR.roots(y, float(np.sign(x)))
        )


def test_nonunique_moments() -> None:
    """A positive root can have a second positive partner."""
    y: float = SENSOR.rms(0.02, 0.0004)
    assert SENSOR.roots(y, 1.0) == pytest.approx((0.02, 0.108))
    assert not SENSOR.roots(y, -1.0)
    assert SENSOR.bounds(0.013) is None
    assert SENSOR.bounds(0.013, True) is not None
    assert SENSOR.rms(-0.02, 0.0004) > y
    with pytest.raises(ValueError):
        SENSOR.rms(0.2, 0.01)
    with pytest.raises(ValueError):
        SENSOR.rms(0.2, 0.04, 0.01)


def test_integrated_support() -> None:
    """Integer timestamps preserve nanosecond gaps at real clock epochs."""
    t: int = 1798528947993295229
    edges: tuple[int, ...] = (t, t + 9, t + 12)
    assert window_moments(edges, (0.2, -0.2), t + 3, t + 11) == pytest.approx(
        (0.1, 0.04)
    )
    with pytest.raises(ValueError):
        window_moments(edges, (0.1, 0.2), t - 1, t + 1)


def test_symmetry_and_hidden_pickup() -> None:
    """The same mechanical trajectory has direction-dependent indications."""
    pos = forecast(BASE, 59, 12.0, 0, 150000000, 80000000, (PAIR,))
    neg = forecast(BASE, -59, 12.0, 0, 150000000, 80000000, (PAIR,))
    np.testing.assert_allclose(pos.outputs, -np.array(neg.outputs))
    assert pos.rms_a[0][0] < neg.rms_a[0][0]
    assert pos.stopped and pos.breakaway and pos.outputs[6] > 0
    coast = forecast(replace(BASE, freewheel=True), 59, 12.0, 0, 150000000, 80000000)
    assert coast.outputs[6] > pos.outputs[6]
    absent = forecast(replace(BASE, contact_ns=None), 59, 12.0, 0, 150000000, 80000000)
    assert not absent.pickup and not any(abs(x) for x in absent.outputs)
    blocked = forecast(
        replace(BASE, delay_ns=200000000), 59, 12.0, 0, 150000000, 80000000
    )
    assert blocked.pickup and not blocked.breakaway and blocked.outputs[3] > 0
    lost = forecast(replace(BASE, loss_ns=45000000), 59, 12.0, 0, 150000000, 80000000)
    assert lost.outputs[3] == 0 and lost.outputs[7] < pos.outputs[7]
    with pytest.raises(ValueError):
        advance(State(), BASE, 1, 0.02, True, False)


def test_bracket_and_braking() -> None:
    """Only confirmed zero may be used for post-zero samples."""
    args: tuple[int, float, int, int, int] = (59, 12.0, 20000000, 50000000, 70000000)
    early: Case = replace(BASE, edge_fraction=0)
    a = forecast(early, *args, (PAIR,), 0)
    b = forecast(BASE, *args, (PAIR,), 0)
    assert a.outputs[4] > b.outputs[4] and b.outputs[0] >= b.outputs[4]
    assert forecast(early, *args, (PAIR,), 0) == forecast(
        early, 59, 12.0, 0, 50000000, 70000000, (PAIR,)
    )
    with pytest.raises(ValueError):
        forecast(early, *args, (PAIR,), 30000000)


def test_causality() -> None:
    """Deduplicate by source and gate on actual availability."""
    ensemble: tuple[Case, ...] = (BASE, replace(BASE, contact_ns=None))
    before = predict(ensemble, -59, 12.0, 0, 150000000, 60000000)
    assert predict(ensemble, -59, 12.0, 0, 150000000, 60000000, (PAIR,)) == before
    after = predict(ensemble, -59, 12.0, 0, 150000000, 75000000, (PAIR,))
    assert after.pickup > before.pickup
    assert np.min(np.linalg.eigvalsh(after.covariance)) > -1e-12
    overlap: Pair = replace(PAIR, stamp_ns=58000000, end_ns=58000000)
    assert (
        predict(ensemble, -59, 12.0, 0, 150000000, 75000000, (overlap, PAIR)) == after
    )
    with pytest.raises(ValueError):
        predict(ensemble, -59, 12.0, 0, 150000000, 75000000, (PAIR, PAIR))
    with pytest.raises(ValueError):
        predict(
            (BASE, replace(BASE, fraction_bits=15)), 59, 12.0, 0, 150000000, 70000000
        )
    with pytest.raises(ValueError):
        forecast(BASE, 0, 12.0, 0, 150000000, 70000000)
