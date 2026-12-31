################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Regression cases for signed relative measurements on a replayable timeline."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.world.factors import Estimate
from oasis_perception.world.smoothing import Conflict
from oasis_perception.world.smoothing import fit
from oasis_perception.world.travel import Exposure
from oasis_perception.world.travel import Policy
from oasis_perception.world.travel import Reading
from oasis_perception.world.travel import Window


def stamp(i: int, cam: str = "station", era: str = "E") -> Exposure:
    return Exposure(
        cam,
        era,
        str(i),
        NS + 50000000 * i,
        50000000 * (i + 1),
        i,
        4000000,
        {"clock": (0.0001,)},
        "pixel/" + cam + str(i),
    )


NS: int = 10**9
POLICY: Policy = Policy(
    lag_ns=2 * NS,
    blind_ns=300000000,
    gap_ns=150000000,
    forecast_ns=120000000,
    density=0.02,
    max_rows=50,
    max_standardized=6.0,
)


def anchor(i: int, cam: str = "station", x: float | None = None) -> Reading:
    e: Exposure = stamp(i, cam)
    return Reading(
        None,
        e,
        0.4 + 0.02 * i if x is None else x,
        {e.pixels: (0.001,), "rail": (0.004,)},
        frozenset(["lens"]),
        {"alignment": 0.003},
    )


def pair(i: int, ds: float = 0.02) -> Reading:
    a: Exposure = stamp(i)
    b: Exposure = stamp(i + 1)
    return Reading(
        a,
        b,
        ds,
        {a.pixels: (-0.0003,), b.pixels: (0.0003,), f"lk{i}": (0.0005,)},
        frozenset(["occlusion"]),
        {},
    )


def window() -> Window:
    w: Window = Window(POLICY, NS - 1, "world")
    w.bind("station", "E")
    return w


def test_signed_pair() -> None:
    r: list[Reading] = [anchor(0), anchor(1), pair(0), pair(1), anchor(2)]
    t = fit(r, POLICY)
    assert t.state(1100000000).mean == pytest.approx([0.44, 0.4])
    assert t.state(NS).covariance is None
    d = t.change(NS, 1100000000)
    assert d.mean[0] == pytest.approx(0.04)
    assert abs(d.factors["rail"][0, 0]) < 1e-12
    assert abs(t.state(NS).factors["clock"][0, 0] + 0.00004) < 1e-12
    assert t.nis == pytest.approx(0)
    assert t.rank == 3
    assert t.acceleration(NS, 1050000000, 1100000000).mean[0] == pytest.approx(
        0, abs=1e-8
    )
    assert t.passage(NS, 1050000000, Estimate(np.array([0.41]))).mean[
        0
    ] == pytest.approx(0.025)


def test_retraction_and_late_exact() -> None:
    w: Window = window()
    now: int = NS + 110000000
    for z in (anchor(2), pair(1), pair(0), anchor(0)):
        assert w.insert(z, now)
    assert not w.insert(anchor(2), now)
    before = w.solve(now)
    assert before is not None
    assert w.solve(now) is before
    assert w.insert(anchor(1), now)
    w.retract(stamp(1), now)
    after = w.solve(now)
    assert after is not None and len(after.rows) == 2
    with pytest.raises(ValueError):
        w.insert(pair(0), now)
    w.bind("station", "B")
    assert w.solve(now) is None
    with pytest.raises(ValueError):
        w.insert(anchor(2), now)


def test_shared_and_dependent_rows() -> None:
    a, b = anchor(0), anchor(1)
    p: Reading = replace(
        pair(0), factors={a.end.pixels: (-0.001,), b.end.pixels: (0.001,)}
    )
    original = fit([a, b], POLICY)
    copy = fit([b, p, a], POLICY)
    np.testing.assert_allclose(original.joint.mean, copy.joint.mean, atol=1e-12)
    np.testing.assert_allclose(
        original.joint.cross(original.joint), copy.joint.cross(copy.joint), atol=1e-14
    )
    assert copy.rank == 0
    with pytest.raises(Conflict):
        fit([a, b, replace(p, metres=0.03)], POLICY)
    with pytest.raises(Conflict):
        fit([a, b, pair(0, 0.11)], POLICY)
    with pytest.raises(ValueError):
        fit([pair(0)], POLICY)
    with pytest.raises(ValueError):
        fit([a, b, replace(pair(0), factors={})], POLICY)
    with pytest.raises(ValueError):
        fit(
            [
                a,
                b,
                replace(
                    pair(0),
                    factors={a.end.pixels: (0.001, 0.002), b.end.pixels: (0.002,)},
                ),
            ],
            POLICY,
        )


def test_async_and_overlap() -> None:
    w = window()
    w.bind("falcon", "F")
    z: Reading = anchor(1, "falcon", 0.404)
    z = replace(
        z, end=replace(z.end, epoch="F", stamp_ns=NS + 10000000, exposure_ns=24000000)
    )
    for r in [anchor(0), anchor(2), z, pair(0), pair(1)]:
        w.insert(r, NS + 100000000)
    sol = w.solve(NS + 100000000)
    assert sol is not None
    assert sol.times[1] == z.end.stamp_ns
    assert sol.state(NS).mean[1] == pytest.approx(0.4)
    w.cut("falcon")
    cut = w.solve(NS + 100000000)
    assert cut is not None and cut.times[1] != z.end.stamp_ns
    with pytest.raises(ValueError):
        w.bind("falcon", "F")
    with pytest.raises(ValueError):
        w.insert(z, NS + 100000000)


def test_occlusion_cut_and_order() -> None:
    w = window()
    w.insert(anchor(0), NS)
    w.insert(pair(0), NS + 50000000)
    w.insert(pair(6), NS + 350000000)
    assert w.solve(NS + 350000000) is None
    w.insert(anchor(7), NS + 350000000)
    assert w.solve(NS + 350000000) is not None
    with pytest.raises(ValueError):
        replace(pair(6), start=stamp(3))
    with pytest.raises(ValueError):
        w.insert(anchor(8), NS + 350000000)
    assert w.solve(NS + 480000000) is None
    with pytest.raises(ValueError):
        w.insert(anchor(0), NS + 3000000000)
    with pytest.raises(ValueError):
        w.solve(NS)


def test_repeated_stationary_and_forecast() -> None:
    fixes: list[Reading] = [anchor(i, x=0.4) for i in range(18)]
    sol = fit(fixes, POLICY)
    last: int = sol.observed_ns
    early: int = last + 30000000
    late: int = last + 90000000
    ahead = sol.predict(early, late)
    assert ahead.observed_ns == last
    cov: np.ndarray = sol.state(last).cross(sol.state(last))
    assert cov[0, 0] > 0.004**2
    for t in [early, late]:
        dt: float = (t - last) * 1e-9
        # Check the full forecast variance including the cross term
        want: float = (
            cov[0, 0]
            + dt * (2 * cov[0, 1] + dt * cov[1, 1])
            + POLICY.density * dt**3 / 3
        )
        assert ahead.state(t).cross(ahead.state(t))[0, 0] == pytest.approx(want)
    assert ahead.state(early).cross(ahead.state(late))[0, 0] > 0.004**2
    with pytest.raises(ValueError):
        sol.predict(last + 500000000)
    with pytest.raises(ValueError):
        ahead.passage(last, late, Estimate(np.array([0.41])))


def test_lap_and_reversal() -> None:
    sol = fit([anchor(i) for i in range(5)], POLICY)
    t0 = sol.passage(NS, NS + 50000000, Estimate(np.array([0.41])))
    t1 = sol.passage(NS + 150000000, NS + 200000000, Estimate(np.array([0.47])))
    from oasis_perception.world.rail import difference

    lap = difference(t1, t0)
    assert lap.mean[0] == pytest.approx(0.15)
    assert abs(lap.factors["rail"][0, 0]) < 1e-12
    assert abs(lap.factors["clock"][0, 0]) < 1e-12
    assert t0.factors["rail"][0, 0] == pytest.approx(-0.01)
    reverse = fit([anchor(0), anchor(1, x=0.38)], POLICY)
    assert reverse.change(NS, NS + 50000000).mean[0] < 0


def test_world_bridge(tmp_path: Path) -> None:
    import json

    from oasis_perception.world.evidence import Evidence
    from oasis_perception.world.evidence import transform
    from oasis_perception.world.runtime import authority
    from oasis_perception.world.survey import load

    path: Path = (
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    spec: dict = load(path)
    db: Path = tmp_path / "world.db"
    later: int = NS + 50000000
    with authority(db, spec) as world:
        runtime = Evidence(world, NS - 1)
        consumer = runtime.fusion(POLICY, "boxcar/cw/0", Estimate(np.array([0.16])))
        with pytest.raises(ValueError):
            consumer.insert(anchor(0), NS)
        consumer.bind(
            "station",
            "E",
            survey=world.survey,
            confirmed_ns=NS,
            until_ns=2 * NS,
            now=NS,
            view=1,
        )
        consumer.insert(anchor(0), NS)
        consumer.insert(pair(0), later)
        record = consumer.query(later + 1000000)
        assert record is not None
        assert record["observed_ns"] == later and record["prediction"]
        assert record["anchor_ns"] == NS and record["absolute_covariance"] is None
        pose = record["fusion"]["body"]
        np.testing.assert_allclose(
            transform(record["xyz_xyzw"]), pose["mean"], atol=1e-8
        )
        np.testing.assert_allclose(
            np.array(record["legacy_covariance"]).reshape(6, 6),
            pose["conditional_covariance"],
        )
        assert json.loads(json.dumps(record, allow_nan=False))["views"] == 1
        with pytest.raises(ValueError):
            runtime.boxcar(record | {"revision": "obsolete"}, later + 1000000)
        relay = runtime.consume(json.loads(json.dumps(record)), later + 1000000)
        assert relay["current_observation"] is False
        assert relay["body"] == pose
        assert relay["state_pose_cross"] == record["fusion"]["state_pose_cross"]
        world.quarantined.add("station")
        assert consumer.query(later + 2000000) is None
    with authority(db, spec) as recovered:
        tracker = Evidence(recovered, later).fusion(
            POLICY, "boxcar/cw/0", Estimate(np.array([0.16]))
        )
        assert tracker.query(later + 3000000) is None
        with pytest.raises(ValueError):
            tracker.bind(
                "station",
                "E",
                survey=recovered.survey,
                confirmed_ns=NS,
                until_ns=2 * NS,
                now=later + 3000000,
            )


def test_ego_and_compression() -> None:
    from oasis_perception.world.relative import projected_flow

    tang: Estimate = Estimate(np.array([120.0, 160.0]))
    ego: Estimate = Estimate(np.array([5.0, -3.0]), {"yaw": np.array([[1.0], [0.4]])})
    seen: Estimate = Estimate(
        ego.mean + 0.01 * tang.mean,
        {"yaw": ego.factors["yaw"], "codec": np.eye(2) * 0.5},
        frozenset(["occlusion"]),
    )
    result = projected_flow(seen, ego, tang)
    assert result.mean[0] == pytest.approx(0.01)
    assert result.factors["yaw"][0, 0] == pytest.approx(0.0)
    assert result.covariance is None
    assert result.cross(result)[0, 0] == pytest.approx(0.0025**2)


def test_native_signed_motion() -> None:
    from oasis_perception.world.relative import constraint
    from oasis_perception.world.relative import station
    from oasis_perception.world.relative import station_columns
    from test_rear_uncertainty import fixture

    spec = fixture() | {"edge_to_contact_mm": 1.25}
    a, b = stamp(0), stamp(1)
    n = len(station_columns())
    eye = np.eye(n)
    errors = Estimate(
        np.zeros(n),
        {
            a.pixels: (eye[:, [0]] - eye[:, [-2]]) * 0.1,
            b.pixels: (eye[:, [-4]] + eye[:, [-2]]) * 0.1,
            "offset": eye[:, [-1]] * 0.25,
        },
    )
    dt = Estimate(np.array([0.05]))
    pair = station(spec, (420.0, 290.0), (424.0, 290.0), 4.0, dt, errors)
    assert pair.joint.mean[5] == pytest.approx(pair.joint.mean[4] / 0.05)
    assert pair.joint.factors["offset"][4, 0] == 0
    assert pair.joint.factors["offset"][0, 0] == pytest.approx(0.00025)
    ds = pair.joint.select([4])
    with pytest.raises(ValueError):
        constraint(a, b, ds, stochastic_basis="delete-one sensitivity", bounds={})
    edge = constraint(a, b, ds, stochastic_basis="calibrated", bounds={})
    assert set(edge.factors) >= {a.pixels, b.pixels}
    for i in (0, 1, 7, 11, 16, 21, 26, 34, 35, 36):

        def perturbed(h: float) -> np.ndarray:
            p = eye[i] * h
            k = np.array(spec["K"], float)
            k[0, 0] += p[7]
            d = np.array(spec["D"]) + p[11:16]
            from test_rear_uncertainty import rotation

            pose = np.linalg.inv(spec["camera_from_T0_mm"])
            base = np.array([0.0, 168.0, 19.2])
            tilt = rotation(p[25:28]).T
            pose[:3, :3] = tilt @ rotation(p[19:22]) @ pose[:3, :3]
            pose[:3, 3] = base + tilt @ (pose[:3, 3] + p[16:19] - base - p[22:25])
            adjusted = spec | {"K": k, "D": d, "camera_from_T0_mm": np.linalg.inv(pose)}
            return station(
                adjusted,
                (420.0 + p[0], 290.0 + p[1]),
                (424.0 + p[-4], 290.0 + p[-3]),
                4.0 + p[-2],
                dt,
                errors,
            ).joint.mean[:5]

        np.testing.assert_allclose(
            (perturbed(1e-5) - perturbed(-1e-5)) / 2e-5,
            pair.derivative[:, i],
            atol=5e-9,
        )


def test_blind_reacquisition() -> None:
    w = window()
    t = stamp(8).stamp_ns
    for r in [anchor(0), *[pair(i) for i in range(8)]]:
        w.insert(r, t)
    assert w.solve(t) is None
    w.insert(anchor(8, x=1.1), t)
    sol = w.solve(t)
    assert sol and sol.times == (t,) and sol.joint.size == 1


def test_overlapping_snapshots_and_lap() -> None:
    from oasis_perception.world.rail import difference
    from oasis_perception.world.smoothing import align
    from oasis_perception.world.smoothing import lap

    a = fit([anchor(i) for i in range(4)], POLICY)
    b = fit([anchor(i) for i in range(1, 5)], POLICY)
    l, r = align(a, b)
    for base, other in ((a, l), (b, r)):
        np.testing.assert_allclose(
            base.joint.cross(base.joint), other.joint.cross(other.joint), atol=1e-15
        )
    # Inserting an additional latent process knot cannot change a prediction.
    t = stamp(4).stamp_ns
    f, g = align(a.predict(t), a.predict(t - 20000000, t))
    diff = difference(f.state(t), g.state(t))
    assert np.max(abs(diff.cross(diff))) < 1e-20
    zero = Estimate(np.array([0.41]), {"post": np.array([[0.002]])})
    one = Estimate(np.array([0.47]), zero.factors)
    args = a, (a.times[0], a.times[1]), zero, b, (b.times[-2], b.times[-1]), one
    duration = lap(*args, direction=1)
    assert duration.mean[0] == pytest.approx(0.15)
    for key in ("post", "clock", "rail"):
        assert abs(duration.factors[key][0, 0]) < 1e-11
    with pytest.raises(ValueError):
        lap(*args, direction=-1)
    with pytest.raises(ValueError):
        a.passage(a.times[0], a.times[2], zero)


def test_correlated_cameras_and_exposure_identity() -> None:
    w = window()
    w.bind("hallway", "E")
    for name in ("hallway", "station"):
        w.insert(anchor(0, name), NS)
    s = w.solve(NS)
    assert s
    assert s.joint.cross(s.joint)[0, 0] == pytest.approx(0.004**2 + 0.001**2 / 2)
    with pytest.raises(ValueError):
        w.insert(replace(anchor(0), end=replace(stamp(0), uid="alias")), NS)
    remaining = w.solve(NS)
    assert (
        remaining
        and len(remaining.rows) == 1
        and remaining.rows[0].end.camera == "hallway"
    )


def test_exposure_centroid_and_clock_correlation() -> None:
    from oasis_perception.world.relative import effective_time

    clock = Estimate(np.array([0.001]), {"clock": np.array([[2e-5]])})
    row = Estimate(np.array([220.0]), {"edge": np.array([[0.1]])})
    readout = Estimate(np.array([1.0e-5]), {"clock": np.array([[-1.0e-8]])})
    length = Estimate(np.array([0.004]))
    fraction = Estimate(
        np.array([0.5]), {"blur": np.array([[0.08]])}, frozenset(["shutter"])
    )
    t = effective_time(clock, row, readout, length, fraction)
    assert t.mean[0] == pytest.approx(0.0052)
    assert t.factors["clock"][0, 0] == pytest.approx(2e-5 - 220e-8)
    assert t.factors["blur"][0, 0] == pytest.approx(0.00032)
    assert t.factors["edge"][0, 0] == pytest.approx(1e-6)
    rows = []
    for i in range(2):
        r = anchor(i)
        e = replace(
            r.end,
            header_ns=r.end.stamp_ns - 5200000,
            clock={k: tuple(v[0]) for k, v in t.factors.items()},
            timing_unresolved=t.unresolved,
        )
        rows.append(replace(r, end=e))
    sol = fit(rows, POLICY)
    assert "shutter" in sol.joint.unresolved
    assert sol.state(NS).factors["blur"][0, 0] == pytest.approx(-0.4 * 0.00032)
    assert abs(sol.change(NS, stamp(1).stamp_ns).factors["blur"][0, 0]) < 1.0e-12


def test_exact_registration_expiry_and_renewal(tmp_path: Path) -> None:
    from oasis_perception.world.evidence import Evidence
    from oasis_perception.world.runtime import authority
    from oasis_perception.world.survey import load

    spec = load(
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    with authority(tmp_path / "db", spec) as owner:
        tracker = Evidence(owner, NS - 1).fusion(
            POLICY, "unit/0", Estimate(np.array([0.160]))
        )
        for i in (0, 1):
            t = stamp(i).stamp_ns
            tracker.bind(
                "station",
                "E",
                survey=owner.survey,
                confirmed_ns=t,
                until_ns=t + 100000000,
                now=t,
                view=1,
            )
        # Exact evidence for the earlier valid exposure is delivered late.
        tracker.insert(anchor(0), t)
        tracker.insert(pair(0), t)
        assert tracker.solve(t + 99999999)
        assert tracker.solve(t + 100000000) is None
        with pytest.raises(ValueError):
            tracker.bind(
                "station",
                "E",
                survey=owner.survey,
                confirmed_ns=t,
                until_ns=t + 200000000,
                now=t + 100000000,
                view=1,
            )
