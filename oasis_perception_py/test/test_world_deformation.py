################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent material/T0 checks. All values are synthetic SI quantities."""

from __future__ import annotations

from dataclasses import replace
from hashlib import sha256

import cv2
import numpy as np
import pytest
from oasis_perception.world.deformation import Binding
from oasis_perception.world.deformation import Interval
from oasis_perception.world.deformation import Sample
from oasis_perception.world.deformation import cross_level
from oasis_perception.world.deformation import planar_delta
from oasis_perception.world.factors import Estimate
from oasis_perception.world.rail import Track
from oasis_perception.world.rail import difference
from test_world_flow import NS
from test_world_flow import stamp


def track() -> Track:
    # The first metre is an exact straight, the second closes the test seam
    p = Estimate(np.zeros(3))
    tangent = Estimate(np.array([1.0, 0.0]))
    bank = Estimate(np.zeros(1))
    return Track(
        np.array([0.0, 1.0, 2.0]),
        [p, Estimate(np.array([1.0, 0.0, 0.0])), p],
        [tangent] * 3,
        [bank] * 3,
    )


MODEL = Binding(
    "rev",
    "survey",
    "build",
    "model",
    "support",
    "lens",
    "registration",
    "cw",
    "station",
    "E",
)
POINT = Estimate(np.zeros(3))
SPAN = Estimate(np.array([0.16]))
AXIS = Estimate(
    np.array(
        [
            [-1.0, 0.0, 0.0, 0.19],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
)
PLANE = Estimate(np.array([0.04]))


def sample(i: int, x: float) -> Sample:
    e = stamp(i)
    pose = np.eye(4)
    pose[0, 3] = x
    shared = np.zeros((6, 1))
    shared[0] = 0.002
    return Sample(
        MODEL,
        e,
        e.stamp_ns + 1000,
        e.stamp_ns + 90000000,
        sha256(str(i).encode()).hexdigest(),
        "synthetic",
        (0.0, 0.5),
        Estimate(pose, {"shared": shared}),
        Estimate(np.eye(4), {"shared": shared}),
        {},
        {"fixture": (0.001, 0.002)},
        frozenset({"unsupported load interaction"}),
    )


def moving(i: int = 0) -> Interval:
    a = sample(i, -0.002)
    b = sample(i + 1, 0.002)
    s = Estimate(np.array([0.15]), {"shared": np.array([[-0.002]])})
    base = track()
    now = b.receipt_ns
    return Interval(
        a.locate(base, MODEL, now, s, SPAN), b.locate(base, MODEL, now, s, SPAN), now
    )


def test_fixed_on_moving_rail() -> None:
    pair = moving()
    assert pair.relative_speed().mean[0] == 0
    v = pair.velocity(POINT)
    np.testing.assert_allclose(v.mean, [0.08, 0.0, 0.0], atol=1e-14)
    np.testing.assert_allclose(
        pair.carrier(track()).mean, [0.004, 0.0, 0.0], atol=1e-14
    )
    np.testing.assert_allclose(pair.a.camera_from_rail.factors["shared"], 0, atol=1e-14)
    np.testing.assert_allclose(pair.a.t0_from_body.factors["shared"], 0, atol=1e-14)
    assert pair.a.camera_from_body.factors["shared"][0, 0] == pytest.approx(-0.002)
    assert v.covariance is None
    t = pair.passage(POINT, AXIS, PLANE, direction=-1, origin_ns=NS)
    assert t.mean[0] == pytest.approx(0.025)
    assert t.factors["clock"][0, 0] == pytest.approx(0.0001)
    with pytest.raises(ValueError):
        pair.passage(POINT, AXIS, PLANE, direction=1, origin_ns=NS)
    # Two synthetic homologous brackets share a plane and a clock
    later = moving(200).passage(POINT, AXIS, PLANE, direction=-1, origin_ns=NS)
    lap = difference(later, t)
    assert lap.mean[0] == pytest.approx(10.0)
    np.testing.assert_allclose(lap.factors["clock"], 0, atol=1e-15)
    assert lap.covariance is None


def test_sparse_cross_level_and_yaw() -> None:
    base = track()
    e = sample(0, 0.0)
    p = np.array([0.01, -0.005, 0.002, 0.001, -0.003, 0.006])
    g = np.array([-0.003, 0.004, 0.002, -0.005, 0.008, 0.006])
    v = np.array([0.002, -0.001, 0.001, 0.003, -0.004, 0.002])

    def perturb(t: float) -> Estimate:
        rot = cv2.Rodrigues(t * g[3:])[0]
        pose = np.eye(4)
        pose[:3, :3] = rot
        pose[:3, 3] = t * g[:3]
        frame = replace(
            e,
            local={0: Estimate(p + t * v, {"joint": v[:, None]})},
            rigid=Estimate(pose, {"joint": g[:, None]}),
        )
        s = Estimate(np.array([0.15 + 0.001 * t]), {"joint": np.array([[0.001]])})
        return frame.locate(base, MODEL, e.receipt_ns, s, SPAN).t0_from_body

    mid = perturb(0.0)
    h = 1e-5
    delta = (perturb(h).mean - perturb(-h).mean) / (2 * h)
    skew = delta[:3, :3] @ mid.mean[:3, :3].T
    numeric = np.r_[delta[:3, 3], skew[2, 1], skew[0, 2], skew[1, 0]]
    np.testing.assert_allclose(mid.factors["joint"][:, 0], numeric, atol=1e-9)
    assert base.contacts[0] is base.contacts[-1]
    np.testing.assert_array_equal(base.contacts[0].mean, 0.0)
    np.testing.assert_array_equal(base.banks[0].mean, 0.0)


def test_incompatible_or_occluded_support() -> None:
    x = sample(0, 0.0)
    s = Estimate(np.array([0.15]))
    proof = x.provenance()
    assert Sample.read(proof, x.exposure).provenance() == proof
    with pytest.raises(ValueError):
        Sample.read(proof, stamp(1))
    for y in (
        replace(x, interval=(0.0, 0.3)),
        replace(x, interval=(0.2, 0.5)),
        replace(x, binding=replace(MODEL, model="new")),
        replace(x, binding=replace(MODEL, revision="new")),
        replace(x, local={2: Estimate(np.zeros(6))}),
    ):
        with pytest.raises(ValueError):
            y.locate(track(), MODEL, x.receipt_ns, s, SPAN)
    a = moving()
    with pytest.raises(ValueError):
        Interval(a.a, a.b, x.until_ns)
    with pytest.raises(ValueError):
        Interval(a.a, moving(1).b, a.used_ns)


def test_pivot_and_cross_level() -> None:
    pivot = Estimate(np.array([0.208, 0.168, 0.0128]))
    shift = Estimate(np.array([0.001, -0.001, 0.0]))
    angle = Estimate(np.array([0.006]), {"yaw": np.ones((1, 1))})
    step = planar_delta(pivot, shift, angle)
    moved = step.apply(pivot)
    np.testing.assert_allclose(moved.mean, pivot.mean + shift.mean)
    np.testing.assert_allclose(moved.factors["yaw"], 0.0, atol=1e-14)
    origin = Estimate(np.array([0.0, 0.168, 0.0192]))
    h = 1e-6

    def at(t: float) -> np.ndarray:
        return planar_delta(pivot, shift, Estimate(angle.mean + t)).apply(origin).mean

    np.testing.assert_allclose(
        step.apply(origin).factors["yaw"][:, 0], (at(h) - at(-h)) / (2 * h), atol=1e-10
    )
    offset = Estimate(np.array([0.001]), {"fixture": np.array([[0.001]])})
    span = Estimate(np.array([0.04]), {"fixture": np.array([[0.04]])})
    roll = cross_level(offset, span)
    assert roll.mean[0] > 0
    np.testing.assert_allclose(roll.factors["fixture"], 0.0, atol=1e-14)
