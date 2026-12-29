# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""As-of camera revision and Station return comparisons."""
from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.async_contacts import Exposure
from oasis_control.measurement.contact_stream import Contact
from oasis_control.train.multicamera_return import Delivery
from oasis_control.train.multicamera_return import covariance
from oasis_control.train.multicamera_return import replay
from oasis_control.train.multicamera_return import select
from oasis_control.train.predictive_return import Anchor
from oasis_control.train.predictive_return import Pulse


U = np.ones(3)
A = Anchor("a", 10, 10, 10, 10, 0.14 * U, 0 * U, U)
P = Pulse(
    "a", 10, 10, 59, 0.01 * U, 0.16 * U, 0 * U, np.arange(3.0), 2 * U, 0.4 * U, 1.3 * U
)
T = 100000000
C = Contact(
    "color",
    "boot",
    "cal",
    T,
    5,
    1,
    "native",
    T + 1,
    T + 2,
    "exact",
    "full",
    0.144,
    1e-6,
    0.003,
    None,
    None,
    8,
    None,
    "a",
)
X = Delivery(C, T + 3, "pose", {"T0": 0.001, "hall": 0.003})
Y = replace(X, contact=replace(C, camera="depth"))
E = {x.key: ("cal", "pose") for x in (X, Y)}


def test_arrival_and_replacement() -> None:
    early = replace(X, contact=replace(C, status="provisional"))
    exact = replace(
        X,
        contact=replace(C, revision=2, parent="a", digest="b"),
        registration="new",
        consumed_ns=T + 5,
    )
    retract = replace(
        X,
        contact=replace(C, revision=3, parent="b", digest="c", status="retract"),
        registration="new",
        consumed_ns=T + 6,
    )
    decoded = replace(X, contact=replace(C, source="decoded", digest="d"))
    tape = (retract, decoded, exact, early, early)
    assert not select(tape, T + 2, E).rows
    assert not select(tape, T + 3, E).rows
    assert select(tape, T + 3, E, early=True).rows == (early,)
    assert not select(tape, T + 5, E).rows
    epochs = {X.key: ("cal", "new")}
    assert select(tape, T + 5, epochs).rows == (exact,)
    assert not select(tape, T + 6, epochs, early=True).rows
    assert not select((exact,), T + 5, epochs).rows
    assert select(tape, T + 6, epochs, assimilated={X.key: "b"}).rollback


def test_clock_and_lineage() -> None:
    for bad in (
        replace(X, consumed_ns=T + 1),
        replace(X, contact=replace(C, sensor_ns=10)),
        replace(X, contact=replace(C, s_m=0.2)),
        replace(X, contact=replace(C, sequence=4)),
    ):
        assert not select([X, bad], T + 5, E).rows
    for missing in (
        replace(X, consumed_ns=None),
        replace(X, factors=None),
        replace(X, contact=replace(C, variance_m2=None)),
    ):
        assert not select([missing], T + 5, E).rows
    window = select((X, Y), T + 5, E, assimilated={X.key: "a"})
    assert window.rows == (Y,) and not window.rollback
    with pytest.raises(ValueError):
        replay(A, P, T + 5, select([X], T + 5, E, assimilated={X.key: "b"}))


def test_joint_prediction() -> None:
    window = select((Y, X), T + 5, E)
    assert window.rows == (X, Y)
    r = covariance(window.rows)
    np.testing.assert_allclose(r, 1e-6 * np.eye(2) + 1e-5)
    assert r.mean() > 1e-5
    z = replay(A, P, T + 5, window)
    assert z.exposures == (T, T)
    expected = np.exp(-0.5 * (z.current[:, 0] - 0.144) ** 2 / r.mean())
    np.testing.assert_allclose(z.weights, expected / expected.sum(), rtol=2e-6)
    sign = replay(A, P, T + 5, window, paired={"hall": np.array([1, 0, -1])})
    assert not np.allclose(z.weights, sign.weights)
    with pytest.raises(ValueError):
        replay(A, P, T + 2, window)
    with pytest.raises(ValueError):
        replay(A, P, T + 5, replace(window, rows=(Y, Y)))
    with pytest.raises(ValueError):
        replay(
            replace(A, epoch_ns=T, input_through_ns=T, received_ns=T), P, T + 5, window
        )


def test_expired_parent_and_untouched_other_camera() -> None:
    bad = replace(X, contact=replace(C, parent="wrong", revision=2))
    assert select([X, Y, bad], T + 5, E).rows == (Y,)
    assert select([X, Y, replace(bad, consumed_ns=T + 6)], T + 5, E).rows == (X, Y)


def test_joint_aperture_and_clock() -> None:
    e = Exposure(
        "color", "boot", 5, 8, 8, T, 0, -0.005, 0, 0, 0.01, 0, clock=(("hall", 0.004),)
    )

    def apply(timing: Exposure | None) -> np.ndarray:
        x = replace(X, timing=timing, contact=replace(C, aperture_ns=10000000))
        return replay(A, P, T + 3, select([x], T + 3, E)).weights

    assert not np.allclose(apply(e), apply(None))
    assert not np.allclose(apply(e), apply(replace(e, clock=())))
    assert not np.allclose(apply(e), apply(replace(e, jitter_s=0.02)))
    for bad in (
        replace(e, stamp_ns=9),
        replace(e, width_s=0.02),
        replace(e, center_s=0),
        replace(e, center_s=-0.1),
    ):
        with pytest.raises(ValueError):
            apply(bad)
