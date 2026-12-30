################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Private world contract, archived T0 compatibility and numerical checks."""

from __future__ import annotations

import json
import sqlite3
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest
from oasis_perception.spatial import transform
from oasis_perception.train.track import Track as Legacy
from oasis_perception.world.archive import Record
from oasis_perception.world.archive import accept_mount
from oasis_perception.world.archive import accept_survey
from oasis_perception.world.archive import digest
from oasis_perception.world.archive import recover
from oasis_perception.world.archive import replay
from oasis_perception.world.archive import resolve
from oasis_perception.world.factors import Estimate
from oasis_perception.world.factors import propagate
from oasis_perception.world.factors import root
from oasis_perception.world.factors import stack
from oasis_perception.world.optics import fit_pose
from oasis_perception.world.optics import project
from oasis_perception.world.optics import ray
from oasis_perception.world.optics import triangulate
from oasis_perception.world.panel import calibration
from oasis_perception.world.panel import measure
from oasis_perception.world.rail import crossing
from oasis_perception.world.rail import difference
from oasis_perception.world.rail import speed
from oasis_perception.world.rail import stop
from oasis_perception.world.restart import Session
from oasis_perception.world.survey import load
from oasis_perception.world.survey import registered
from oasis_perception.world.survey import track


def scalar(x: float, sigma: float = 0.0, key: str = "a") -> Estimate:
    return Estimate(np.array([x]), {key: np.array([[sigma]])} if sigma else {})


# The legacy exports must remain readable without ROS
PACKAGE: Path = Path(__file__).resolve().parents[1]
SCENE: Path = PACKAGE.parent / "oasis_visualization/config/train.yml.gz"
TRACK: Path = PACKAGE / "config/track.npz"


def pose_error(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    delta: np.ndarray = a[:3, :3] @ b[:3, :3].T
    return np.r_[a[:3, 3] - b[:3, 3], (delta - delta.T)[[2, 0, 1], [1, 2, 0]] / 2]


def moved(x: Estimate, h: float) -> Estimate:
    d: np.ndarray = x.factors["test"][:, 0] * h
    if x.mean.ndim == 1:
        return Estimate(x.mean + d)
    p: np.ndarray = x.mean.copy()
    p[:3, 3] += d[:3]
    p[:3, :3] = cv.Rodrigues(d[3:])[0] @ p[:3, :3]
    return Estimate(p)


def test_factors() -> None:
    a: Estimate = scalar(3, 2)
    b: Estimate = scalar(1, 2)
    assert difference(a, b).cross(a)[0, 0] == 0
    assert (
        propagate(a.mean, (a, np.array([[0.5]])), (a, np.array([[0.5]]))).cross(a)[0, 0]
        == 4
    )
    assert stack(a, b).cross(stack(a, b)).tolist() == [[4, 4], [4, 4]]
    a.unresolved = frozenset(["bias"])
    assert difference(a, b).covariance is None
    with pytest.raises(ValueError):
        root(np.array([[1.0, 2], [2, 1]]))
    with pytest.raises(ValueError):
        root(np.array([[1.0, 2], [0, 1]]))
    with pytest.raises(ValueError):
        a.compose(Estimate(np.eye(4)))
    with pytest.raises(ValueError):
        difference(a, Estimate(np.ones(1), {"a": np.ones((1, 2))}))


@pytest.mark.parametrize(
    "d", [[], [-0.12, 0.01, 0.001, -0.002, 0.02], [-0.05, 0.01, 0.0, 0.0]]
)
def test_optics(d: list[float]) -> None:
    rng: np.random.Generator = np.random.default_rng(71)

    def sample(x: np.ndarray) -> Estimate:
        return Estimate(x, {"test": rng.normal(size=(6 if x.ndim == 2 else x.size, 1))})

    lens: Estimate = sample(np.array([450.0, 456.0, 320.0, 240.0, *d]))
    camera: Estimate = sample(transform([0.13, 0.02, 0.05], [0.05, 0.1, -0.1]))
    other: Estimate = sample(transform([-0.32, 0.1, 0.05], [0.06, -0.08, 0.1]))
    point: Estimate = sample(np.array([0.3, 0.2, 1.2]))
    uv: Estimate = project(camera, point, lens)
    h: float = 1e-6

    def projection(step: float) -> np.ndarray:
        return project(moved(camera, step), moved(point, step), moved(lens, step)).mean

    np.testing.assert_allclose(
        uv.factors["test"][:, 0],
        (projection(h) - projection(-h)) / (2 * h),
        rtol=1e-7,
        atol=1e-6,
    )
    inputs: list[Estimate] = [
        camera,
        other,
        sample(uv.mean),
        sample(project(other, point, lens).mean + [0.4, -0.2]),
        lens,
    ]

    def intersection(args: list[Estimate]) -> Estimate:
        a, b, p, q, k = args
        return triangulate(ray(a, p, k), ray(b, q, k))

    x: Estimate = intersection(inputs)
    plus, minus = [intersection([moved(a, step) for a in inputs]) for step in [h, -h]]
    np.testing.assert_allclose(
        x.factors["test"][:, 0], (plus.mean - minus.mean) / (2 * h), atol=1e-6
    )
    exact: Estimate = triangulate(
        ray(camera, uv, lens), ray(other, project(other, point, lens), lens)
    )
    np.testing.assert_allclose(exact.mean, point.mean, atol=1e-9)
    np.testing.assert_allclose(exact.factors["test"], point.factors["test"], atol=1e-8)
    with pytest.raises(ValueError):
        triangulate(ray(camera, uv, lens), ray(camera, uv, lens))
    with pytest.raises(ValueError):
        project(camera, Estimate(np.array([0.0, 0.0, -1.0])), lens)
    points: list[Estimate] = [
        sample(p) for p in rng.normal(size=(12, 3)) * 0.1 + [0.0, 0.0, 1.0]
    ]
    pixels: list[Estimate] = [project(camera, p, lens) for p in points]
    fit: Estimate = fit_pose(camera.mean, points, pixels, lens)
    np.testing.assert_allclose(fit.factors["test"], camera.factors["test"], atol=1e-8)
    with pytest.raises(ValueError):
        fit_pose(camera.mean, points[:2], pixels[:2], lens)


def test_scene() -> None:
    world: Record = load(SCENE)
    assert resolve(world, "board").covariance is None
    assert not resolve(world, "board").factors
    assert "tag36h11/7" not in world["frames"]
    fs: cv.FileStorage = cv.FileStorage(str(SCENE), cv.FILE_STORAGE_READ)
    try:
        for view, key in [
            (None, "board"),
            ("hallway", "hallway_board"),
            ("optical", "optical_board"),
            ("station", "station_from_board"),
        ]:
            raw: np.ndarray = fs.getNode(key).mat()
            if view == "station":
                raw = fs.getNode("station").mat() @ raw
            np.testing.assert_allclose(
                resolve(world, "board", view).mean, raw, atol=1e-12
            )
        np.testing.assert_allclose(
            resolve(world, "tag36h11/0").cross(resolve(world, "tag36h11/1")),
            fs.getNode("pose_cov").mat()[:6, 6:12],
            atol=1e-12,
        )
        xyz: Estimate = track(world).contacts[1]
        np.testing.assert_allclose(
            registered(world, "board").cross(xyz)[:3], xyz.cross(xyz)
        )
        c: np.ndarray = fs.getNode("contact_covariance").mat()
        np.testing.assert_allclose(
            xyz.cross(track(world).contacts[30]), c[3:6, 90:93], atol=1e-12
        )
    finally:
        fs.release()


def test_override(tmp_path: Path) -> None:
    override: Path = tmp_path / "room.yml"
    fs: cv.FileStorage = cv.FileStorage(str(override), cv.FILE_STORAGE_WRITE)
    for key, value in [
        ("format", "oasis.landmarks/1"),
        ("frame", "T0"),
        ("datum", "wall-180mm"),
    ]:
        fs.write(key, value)
    fs.write("survey_board", 0)
    fs.write("board", np.eye(4))
    fs.write("board_cov", np.eye(6) * 1e-6)
    fs.write("desks", np.zeros((3, 6)))
    fs.startWriteStruct("prints", cv.FileNode_SEQ)
    fs.endWriteStruct()
    fs.release()
    world: Record = load(SCENE, override)
    assert not world["frames"]["board"]["corrections"]
    assert resolve(world, "board").cross(resolve(world, "board"))[
        0, 0
    ] == pytest.approx(1e-6)
    with pytest.raises(ValueError):
        load(override)


def test_rail_body_and_constraint() -> None:
    world: Record = load(SCENE)
    route = track(world)
    legacy: Legacy = Legacy(TRACK)
    for d in [0.031, 0.154, 0.367, 3.91, 4.27, 6.1, 9.89, -0.01]:
        old: np.ndarray = legacy.pose(d * 1000)
        old[:3, 3] /= 1000
        pose: Estimate = route.body(scalar(d, 1), scalar(0.16))
        np.testing.assert_allclose(pose.mean, old, atol=1e-12)
        h: float = 1e-6
        a, b = [route.body(scalar(d + t), scalar(0.16)).mean for t in (h, -h)]
        np.testing.assert_allclose(
            pose.factors["a"][:, 0], pose_error(a, b) / (2 * h), atol=1e-6
        )
    camera: Estimate = Estimate(np.asarray(world["legacy"]["station"]))
    k: np.ndarray = np.array(world["legacy"]["station_k"])
    lens: Estimate = Estimate(
        np.r_[k[0, 0], k[1, 1], k[:2, 2], np.ravel(world["legacy"]["station_d"])]
    )
    feature: Estimate = Estimate(np.array([0.01, 0.0, 0.05]))
    wheelbase: Estimate = scalar(0.16, 0.0005, "axle")
    s: Estimate = scalar(0.153, 0.001)
    uv: Estimate = project(camera, route.body(s, wheelbase).apply(feature), lens)
    constrained: Estimate = route.constrain(0.153, wheelbase, feature, camera, lens, uv)
    assert constrained.cross(constrained)[0, 0] == pytest.approx(1e-6)
    assert constrained.covariance is None


def test_timing() -> None:
    a, b = scalar(0, 0.01), scalar(0.5, 0.01)
    t: Estimate = scalar(0.25, 0.001, "elapsed")
    v: Estimate = speed(a, b, t)
    assert v.cross(v)[0, 0] == pytest.approx(0.008**2)
    assert crossing(b, a, t, scalar(0.1)).mean[0] == pytest.approx(0.2)
    assert crossing(a, b, t, scalar(0.1)).mean[0] == pytest.approx(0.05)
    with pytest.raises(ValueError):
        crossing(a, b, t, scalar(0.6))
    with pytest.raises(ValueError):
        speed(a, b, scalar(0))
    endpoint: Estimate = stop(b, v, scalar(0.1), scalar(2.0))
    assert endpoint.mean[0] == pytest.approx(1.7)
    assert endpoint.cross(endpoint)[0, 0] == pytest.approx(0.01**2 + (0.008 * 1.1) ** 2)


def fixture() -> tuple[Record, Record]:
    pose: Estimate = Estimate(np.eye(4), {"fixture/one": np.eye(6) * 0.01})
    world: Record = {
        "frame": "T0",
        "survey": "fixture-1",
        "calibration": "example",
        "evidence": "synthetic",
        "frames": {
            "wall": {
                "parent": "T0",
                "kind": "surface",
                "evidence": "synthetic",
                "local": pose.record(),
            }
        },
        "sources": {
            "fixture/one": {"columns": 6, "kind": "model", "evidence": "synthetic"}
        },
    }
    mount: Record = {
        "identity": {
            "device": "test1",
            "lens": "one",
            "calibration": "fixture",
            "grid": "test",
            "width": 640,
            "height": 480,
            "intrinsics": Estimate(
                np.array([400, 400, 320, 240]), unresolved=frozenset(["lens"])
            ).record(),
        },
        "stream": {"boot": "test", "generation": "two", "clock": "sim"},
        "kind": "independent-full",
        "state": "validated",
        "pose": pose.record(),
        "receipt_clock": "sim",
        "observed_ns": 100,
        "exposure_ns": 100,
        "receipt_ns": 101,
        "until_ns": 120,
        "support": "synthetic",
        "epoch": "one",
        "parent": "wall",
        "survey": "fixture-1",
        "world": digest(world),
        "residuals_px": {"corner": [0.01, -0.1]},
        "sources": {},
    }
    return world, mount


def test_recovery(tmp_path: Path) -> None:
    path: Path = tmp_path / "world.db"
    world, mount = fixture()
    first: str = accept_survey(path, None, world)
    second: str = accept_mount(path, first, "test", mount)
    with pytest.raises(ValueError):
        accept_survey(path, first, world)
    with pytest.raises(ValueError):
        accept_mount(path, second, "test", mount)
    # A hard process exit before commit must roll back a spilled write
    code: str = """import os,sqlite3,sys
db=sqlite3.connect(sys.argv[1])
db.execute('PRAGMA cache_size=1')
db.execute('BEGIN IMMEDIATE')
db.execute('UPDATE revisions SET body=zeroblob(1000000)')
os._exit(19)"""
    assert subprocess.run([sys.executable, "-c", code, str(path)]).returncode == 19
    assert recover(path) == (second, replay(path)[1])
    assert replay(path)[0] == second
    assert not replay(path, first)[1]["mounts"]
    third: str = accept_survey(path, second, world)
    assert not replay(path, third)[1]["mounts"]
    assert replay(path, second)[1]["mounts"]["test"] == mount
    with sqlite3.connect(path) as db:
        db.execute("UPDATE revisions SET body='{}' WHERE id=?", (third,))
    db.close()
    with pytest.raises(ValueError):
        replay(path)
    assert replay(path, second)[0] == second


def test_restart(tmp_path: Path) -> None:
    path: Path = tmp_path / "test.db"
    world, mount = fixture()
    first: str = accept_survey(path, None, world)
    key: str = accept_mount(path, first, "test", mount)

    def start() -> Session:
        return Session(
            path, key, digest(world), "test", mount["identity"], mount["stream"], 102
        )

    session: Session = start()
    assert session.prior is not None

    def check(o: Record) -> Estimate | None:
        return session.observe(
            o, now_ns=115, max_age_ns=10, translation_m=0.01, angle_rad=0.03
        )

    assert check(mount) is None
    for i, kind in enumerate(["flow", "partial", "prediction", "independent-full"]):
        fit: Record = mount | {
            "kind": kind,
            "observed_ns": 103 + i,
            "exposure_ns": 103 + i,
            "receipt_ns": 110,
        }
        result: Estimate | None = check(fit)
        assert (result is not None) == (i == 3)
        assert check(fit) is None
    moved_fit: Record = deepcopy(mount)
    moved_fit["pose"]["mean"][0][3] = 0.1
    assert (
        check(moved_fit | {"observed_ns": 111, "exposure_ns": 111, "receipt_ns": 112})
        is None
    )
    assert session.prior is None
    assert check(mount | {"observed_ns": 112, "exposure_ns": 112}) is None
    assert replay(path)[0] == key
    session = start()
    assert check(mount | {"stream": mount["stream"] | {"generation": "three"}}) is None
    assert session.prior is None
    with pytest.raises(ValueError):
        Session(
            path,
            key,
            digest(world),
            "test",
            mount["identity"] | {"lens": "new"},
            mount["stream"],
            102,
        )
    with pytest.raises(ValueError):
        accept_mount(
            path,
            key,
            "test",
            mount
            | {
                "kind": "partial",
                "epoch": "two",
                "exposure_ns": 112,
                "observed_ns": 112,
                "receipt_ns": 113,
            },
        )
    with pytest.raises(ValueError):
        accept_mount(path, key, "other", mount | {"survey": "other"})
    bad: Record = deepcopy(world)
    bad["frames"]["wall"]["parent"] = "wall"
    with pytest.raises(ValueError):
        accept_survey(path, key, bad)
    assert replay(path)[0] == key


def test_contact_ensemble() -> None:
    """Draw the same 7D calibration once per trial for both wheel fixes."""
    spec: Record = json.loads(
        (PACKAGE.parent / "oasis_control/oasis_control/train/contact.json").read_text()
    )
    world: Record = load(SCENE)
    board: Estimate = resolve(world, "board", "station")
    model = calibration(spec, world["survey"])
    with pytest.raises(ValueError):
        calibration(spec, "incompatible")
    with pytest.raises(ValueError):
        calibration(spec | {"parameter_covariance": None}, world["survey"])
    with pytest.raises(ValueError):
        calibration(spec | {"commissioned": False}, world["survey"])
    uv: np.ndarray = np.array([[415.0, 294.0], [245.0, 292.0]])
    results: list[Estimate] = [
        measure(*model, Estimate(p), scalar(0.1072), board) for p in uv
    ]
    assert all(x.covariance is None for x in results)
    joint: Estimate = stack(*(x.select([0]) for x in results))
    predicted: np.ndarray = joint.cross(joint)
    # Independent nonlinear evaluation in the archive's Rodrigues chart
    rng: np.random.Generator = np.random.default_rng(217)
    draws: np.ndarray = rng.multivariate_normal(
        np.zeros(7), np.array(spec["parameter_covariance"]), 12000
    )
    ext: np.ndarray = np.array(spec["camera_from_T0_mm"])
    rot: np.ndarray = cv.Rodrigues(ext[:3, :3])[0].ravel()
    inverse: np.ndarray = np.array([cv.Rodrigues(rot + d)[0].T for d in draws[:, :3]])
    origin: np.ndarray = -np.einsum(
        "nij,nj->ni", inverse, draws[:, 3:6] + ext[:3, 3] / 1000
    )
    samples: list[np.ndarray] = []
    for u, v in uv:
        rays: np.ndarray = cv.undistortPoints(
            np.array([[[u - 46, v], [u, 291.5]]]),
            np.array(spec["K"]),
            np.array(spec["D"]),
        ).reshape(2, 2)
        first, second = [inverse @ np.r_[xy, 1.0] for xy in rays]
        y: np.ndarray = (
            origin[:, 1] + first[:, 1] * (0.1072 - origin[:, 2]) / first[:, 2]
        )
        x: np.ndarray = origin[:, 0] + second[:, 0] * (y - origin[:, 1]) / second[:, 1]
        samples.append(x + draws[:, 6] + spec["edge_to_contact_mm"] / 1000)
    residual: np.ndarray = np.array(samples).T - joint.mean
    energy: np.ndarray = np.sum(
        residual * np.linalg.solve(predicted, residual.T).T, axis=1
    )
    coverage: float = float(np.mean(energy <= -2 * np.log(0.05)))
    print(
        "Contact ensemble",
        len(energy),
        coverage,
        np.mean(energy),
        np.cov(residual.T),
        predicted,
    )
    assert 0.94 < coverage < 0.96
    assert 1.9 < np.mean(energy) < 2.1
    assert np.linalg.norm(np.cov(residual.T) - predicted) < 0.05 * np.linalg.norm(
        predicted
    )


def test_pose_jacobian() -> None:
    rng: np.random.Generator = np.random.default_rng(191)
    xyz: np.ndarray = rng.normal(size=(18, 3)) * 0.18 + [0.0, 0.0, 1.5]
    k: np.ndarray = np.array(
        [[412.0, 0.0, 310.0], [0.0, 460.0, 230.0], [0.0, 0.0, 1.0]]
    )
    lens: Estimate = Estimate(np.array([412.0, 460.0, 310.0, 230.0]))
    uv: np.ndarray = cv.projectPoints(xyz, np.zeros(3), np.zeros(3), k, None)[
        0
    ].reshape(-1, 2)
    noise: np.ndarray = rng.normal(size=uv.shape)
    fit: Estimate = fit_pose(
        np.eye(4),
        [Estimate(x) for x in xyz],
        [Estimate(p, {"test": d[:, None]}) for p, d in zip(uv, noise)],
        lens,
    )
    # Stay above the PnP solver stopping resolution in pixels
    h: float = 0.1

    def solve(step: float) -> np.ndarray:
        ok, r, t = cv.solvePnP(xyz, uv + step * noise, k, None)
        r, t = cv.solvePnPRefineLM(
            xyz, uv + step * noise, k, None, r, t, criteria=(3, 100, 1e-14)
        )
        assert ok
        return np.linalg.inv(transform(t.ravel(), r.ravel()))

    np.testing.assert_allclose(
        fit.factors["test"][:, 0], pose_error(solve(h), solve(-h)) / (2 * h), atol=1e-7
    )


def test_unknown_and_cross_camera_roundtrip(tmp_path: Path) -> None:
    path: Path = tmp_path / "archive.db"
    world, mount = fixture()
    first: str = accept_survey(path, None, world)
    second: str = accept_mount(path, first, "a", mount)
    other: Record = deepcopy(mount)
    other["identity"]["device"] = "test2"
    other["pose"]["unresolved"] = ["mount bias"]
    third: str = accept_mount(path, second, "b", other)
    a, b = [
        Estimate.read(replay(path, third)[1]["mounts"][name]["pose"])
        for name in ("a", "b")
    ]
    assert b.covariance is None
    np.testing.assert_allclose(a.cross(b), np.eye(6) * 0.0001)
    with pytest.raises(ValueError):
        accept_mount(
            path,
            third,
            "c",
            mount
            | {
                "sources": {
                    "fixture/one": {"columns": 5, "kind": "model", "evidence": "other"}
                }
            },
        )


def test_expiry_and_restart_boundary(tmp_path: Path) -> None:
    path: Path = tmp_path / "camera.db"
    world, mount = fixture()
    first: str = accept_survey(path, None, world)
    key: str = accept_mount(path, first, "test", mount)
    stream: Record = mount["stream"] | {"boot": "second"}
    session: Session = Session(
        path, key, digest(world), "test", mount["identity"], stream, 1
    )

    def check(stamp: int, now: int, until: int) -> Estimate | None:
        observation: Record = mount | {
            "stream": stream,
            "exposure_ns": stamp,
            "observed_ns": stamp,
            "receipt_ns": stamp + 1,
            "until_ns": until,
        }
        return session.observe(
            observation, now_ns=now, max_age_ns=3, translation_m=0.001, angle_rad=0.002
        )

    assert check(2, 8, 12) is None
    assert check(3, 5, 4) is None
    assert check(6, 5, 12) is None
    assert check(6, 7, 12) is not None
    accept_survey(path, key, world)
    assert check(8, 9, 12) is None
    assert session.prior is None


def test_wall_observability() -> None:
    from oasis_perception.world.plane import innovation
    from oasis_perception.world.plane import predict
    from oasis_perception.world.plane import transfer
    from oasis_perception.world.update import condition

    m: np.ndarray = transform(np.array([0.2, 1.4, 0.8]), np.array([0.7, 0.2, -0.3]))
    camera: Estimate = Estimate(m, {"test": np.eye(6) * 0.01})
    plane: Estimate = predict(camera)
    j: np.ndarray = plane.factors["test"]
    assert np.linalg.matrix_rank(j) == 3
    assert not j[:, [0, 2, 4]].any()
    ext: Estimate = Estimate(
        transform(np.array([-0.05, 0.001, 0.002]), np.array([0.1, 0.01, 0.03])),
        {"test": np.eye(6) * 0.002},
    )
    target: Estimate = transfer(ext, plane)
    ref: Estimate = predict(camera.compose(ext.inverse()))
    np.testing.assert_allclose(target.mean, ref.mean)
    np.testing.assert_allclose(target.factors["test"], ref.factors["test"], atol=1e-16)
    for i in range(6):

        def sample(h: float) -> np.ndarray:
            def pick(a: Estimate) -> Estimate:
                return moved(
                    Estimate(a.mean, {"test": a.factors["test"][:, i : i + 1]}), h
                )

            return transfer(pick(ext), predict(pick(camera))).mean

        np.testing.assert_allclose(
            (sample(1e-4) - sample(-1e-4)) / 2e-4,
            target.factors["test"][:, i],
            atol=5e-11,
        )
    with pytest.raises(ValueError):
        condition(camera, innovation(camera, plane))
    obs: Estimate = Estimate(plane.mean, {"tape": j}, frozenset(["range scale"]))
    update: Estimate = condition(camera, innovation(camera, obs))
    np.testing.assert_allclose(
        update.cross(update), np.diag([1, 0.5, 1, 0.5, 1, 0.5]) * 1e-4, atol=1e-16
    )
    assert update.covariance is None


def test_authority(tmp_path: Path) -> None:
    from oasis_perception.world.runtime import authority

    world, m = fixture()
    m["stream"]["clock"] = m["receipt_clock"] = "ROS"
    m["limits"] = {"max_age_ns": 10, "translation_m": 0.02, "angle_rad": 0.02}
    db: Path = tmp_path / "world.db"
    decision: Record = {
        "schema": "oasis.accept/1",
        "action": "mount",
        "reviewer": "fixture",
        "camera": "station",
        "mount": m,
        "stamp_ns": 102,
        "evidence": "test",
        "clock": "ROS",
    }
    with authority(db, world) as owner:
        with pytest.raises(BlockingIOError):
            accept_survey(db, owner.revision, world)
        with pytest.raises(BlockingIOError), authority(db, world):
            pass
        first: str = owner.revision
        decision["parent"] = first
        partial: Path = tmp_path / "incomplete"
        partial.write_text(json.dumps(decision))
        assert not owner.poll()
        partial.rename(tmp_path / (first + ".json"))
        assert owner.poll() and not owner.poll()
        second: str = owner.revision
        with pytest.raises(ValueError):
            owner.accept(decision)
    with authority(db, world) as owner:
        assert owner.revision == second and not owner.status()["current"]
        fresh: Record = m | {
            "support": "second",
            "exposure_ns": 110,
            "receipt_ns": 111,
            "observed_ns": 110,
        }
        row: Record = {"camera": "station", "mount": fresh, "revision": second}
        for start, now in [(110, 112), (105, 109), (106, 121)]:
            with pytest.raises(ValueError):
                owner.confirm(row, start, now)
        assert owner.confirm(row, 105, 112).mean.shape == (4, 4)
        with pytest.raises(ValueError):
            owner.confirm(row, 105, 113)
        refined: str = owner.accept(
            decision | {"action": "refine", "parent": second, "mount": fresh}
        )
        relocated: Record = deepcopy(fresh)
        relocated.update(
            support="third", exposure_ns=115, receipt_ns=116, observed_ns=115
        )
        relocated["pose"]["mean"][0][3] = 1.0
        with pytest.raises(ValueError, match="Displaced"):
            owner.confirm(row | {"mount": relocated, "revision": refined}, 105, 116)
        assert not owner.status()["priors"]
        with pytest.raises(ValueError):
            owner.accept(
                decision | {"action": "refine", "parent": refined, "mount": relocated}
            )
        relocated["epoch"] = "moved"
        changed: str = owner.accept(decision | {"parent": refined, "mount": relocated})
        reset: str = owner.accept(
            decision | {"parent": changed, "action": "rollback", "target": second}
        )
        assert owner.snapshot["mounts"]["station"] == m
        with pytest.raises(ValueError):
            owner.accept(decision | {"parent": reset, "mount": relocated})
        with pytest.raises(ValueError):
            owner.confirm(
                row
                | {
                    "revision": reset,
                    "mount": fresh
                    | {
                        "identity": m["identity"] | {"lens": "other"},
                        "exposure_ns": 117,
                        "receipt_ns": 118,
                    },
                },
                116,
                118,
            )
        assert "station" in owner.quarantined
    updated: Record = world | {"survey": "different", "calibration": "other"}
    with authority(db, updated) as owner:
        assert not owner.attached and not owner.status()["priors"]
        with pytest.raises(ValueError):
            owner.accept(
                decision | {"parent": reset, "action": "rollback", "target": second}
            )
        owner.accept(decision | {"parent": reset, "action": "survey", "world": updated})
        assert owner.attached and not owner.snapshot["mounts"]
    assert replay(db, changed)[1]["mounts"]["station"] == relocated


def rail_mount(world: Record) -> Record:
    _, m = fixture()
    m.update(
        parent="T0",
        survey=world["survey"],
        world=digest(world),
        receipt_clock="ROS",
        limits={"max_age_ns": 200000000, "translation_m": 0.01, "angle_rad": 0.01},
    )
    m["stream"]["clock"] = "ROS"
    # Camera registered at J1, with a single common translation
    pose: Estimate = registered(world, "board")
    pose.mean = np.array(world["legacy"]["station"])
    m["pose"] = pose.record()
    k: np.ndarray = np.array(world["legacy"]["station_k"])
    lens: Estimate = Estimate(
        np.r_[k[0, 0], k[1, 1], k[:2, 2], np.ravel(world["legacy"]["station_d"])],
        unresolved=frozenset(["intrinsics"]),
    )
    m["identity"]["intrinsics"] = lens.record()
    return m


def test_runtime_evidence(tmp_path: Path) -> None:
    from oasis_perception.world.evidence import Evidence
    from oasis_perception.world.runtime import authority
    from oasis_perception.world.station import Station

    world: Record = load(SCENE)
    m: Record = rail_mount(world)
    db: Path = tmp_path / "world.db"
    accept_mount(db, accept_survey(db, None, world), "station", m)
    with authority(db, world) as owner:
        runtime: Evidence = Evidence(owner, 200)
        lens: Estimate = Estimate.read(m["identity"]["intrinsics"])
        cam: Estimate = Estimate.read(m["pose"])
        feature: Estimate = Estimate(
            np.array([0.01, 0.0, 0.05]), unresolved=frozenset(["feature"])
        )
        span: Estimate = scalar(0.16, 0.0002, "axle")
        for i, d in enumerate([0.153, 0.155]):
            t: int = 1000000000 + i * 100000000
            pix: Estimate = project(
                cam, runtime.route.body(scalar(d), span).apply(feature), lens
            )
            # New exposure noise, common clock and axle terms
            key: str = f"read/{i}"
            sources: Record = {
                k: {"kind": "measurement", "evidence": "test", "columns": n}
                for k, n in [(key, 2), ("axle", 1), ("clock", 1), ("target", 1)]
            }
            row: Record = {
                "schema": "oasis.feature/1",
                "camera": "station",
                "revision": owner.revision,
                "mount": m
                | {
                    "support": key,
                    "exposure_ns": t,
                    "observed_ns": t,
                    "receipt_ns": t + 1,
                    "until_ns": t + 1000,
                },
                "pixel": Estimate(pix.mean, {key: np.eye(2) * 0.1}).record(),
                "feature": feature.record(),
                "wheelbase": span.record(),
                "sources": sources,
                "vehicle": "fixture",
                "branch": "straight",
                "unique": True,
                "s_m": d,
                "target": scalar(0.154, 0.0002, "target").record(),
                "time_error_s": scalar(0, 0.001, "clock").record(),
                "bounds": {"fixture_m": 0.001},
            }
            out: Record = runtime.consume(row, t + 2)
            assert out["body"]["absolute_covariance"] is None
            assert np.linalg.norm(out["camera_body_cross"]) > 0
            with pytest.raises(ValueError):
                runtime.consume(row, t + 3)
        np.testing.assert_allclose(out["state"]["mean"], [0.155, 0.02], atol=1e-12)
        assert out["crossing_after_first_s"]["mean"] == pytest.approx([0.05])
        assert out["dt"]["factors"]["clock"] == [[0]]
        assert out["lag_covariance"][0][0] != 0
        assert out["first_bounds"] == row["bounds"]
        assert out["state"]["absolute_covariance"] is None
        assert out["state"]["conditional_covariance"][0][1] != 0
        station: Station = Station(runtime)
        source: Record = {
            "schema": "oasis.map-source/1",
            "survey_matches": True,
            "map_ns": 3,
            "survey_ns": 2,
            "installation": owner.installation,
        }
        with pytest.raises(ValueError):
            station.bind(source | {"survey_matches": False})
        station.bind(source)
        params: str = " ".join(
            map(str, np.r_[np.ravel(world["legacy"]["station_k"]), lens.mean[4:]])
        )
        wire: str = (
            f"v1 400 401 402 300 3 1 0 full 48 400 1 {world['survey']} 640 480 {params} displaced nan nan nan nan 1"
        )
        pose: Record = {
            "xyz_xyzw": [0, 1, 1, 0, 0, 0, 1],
            "covariance": (cam.cross(cam) + np.eye(6) * 1e-6).ravel().tolist(),
        }
        assert station.push("pose", 400, pose, 404) is None
        result: Record | None = station.push("support", 400, {"wire": wire}, 405)
        assert result and not result["current"]
        # Rear axle at J1 cancels the shared survey translation exactly
        relative: Estimate = Estimate.read(result["optical_from_body_at_J1"])
        np.testing.assert_allclose(relative.cross(relative)[:3], 0, atol=1e-17)
        assert station.push("support", 400, {"wire": wire}, 405) is None
        # A posterior is never a new visual observation
        b: Estimate = runtime.route.body(scalar(0.153), scalar(0.16))
        rotation: np.ndarray = cv.Rodrigues(b.mean[:3, :3])[0].ravel()
        angle: float = float(np.linalg.norm(rotation))
        q: np.ndarray = np.r_[rotation * np.sin(angle / 2) / angle, np.cos(angle / 2)]
        state: Record = {
            "schema": "oasis.boxcar/1",
            "installation": owner.installation,
            "clock": "ROS",
            "frame": "T0",
            "query_ns": 500,
            "observed_ns": 401,
            "state": [0.153, 0.4],
            "xyz_xyzw": np.r_[b.mean[:3, 3], q].tolist(),
            "covariance": [1.0e-6, 2.0e-6, 2.0e-6, 1.0e-4],
            "unresolved": ["history"],
        }
        invalid_rows: list[Record] = [
            {"installation": "other"},
            {"observed_ns": 501},
            {"covariance": [1.0, 2.0, 2.0, 1.0]},
        ]
        for invalid in invalid_rows:
            with pytest.raises(ValueError):
                runtime.consume(state | invalid, 501)
        result = runtime.consume(state, 501)
        assert result and result["pose_state_cross_term"][0][1] != 0
        assert (
            result["absolute_covariance"] is None and not result["current_observation"]
        )
        with pytest.raises(ValueError):
            runtime.consume(state, 502)


def test_wall_input_and_overlap(tmp_path: Path) -> None:
    from oasis_perception.world.evidence import Evidence
    from oasis_perception.world.plane import observation
    from oasis_perception.world.plane import predict
    from oasis_perception.world.runtime import authority

    world: Record = load(SCENE)
    m: Record = rail_mount(world)
    pose: Estimate = Estimate(
        np.array(world["legacy"]["hallway"]), unresolved=frozenset(["RGB registration"])
    ).inverse()
    m["pose"] = pose.record()
    m["identity"]["depth"] = {
        "frame": "ir",
        "calibration": "depth",
        "rgb_from_ir": Estimate(
            np.eye(4), unresolved=frozenset(["extrinsic"])
        ).record(),
    }
    m["stream"]["depth"] = {
        "boot": "current",
        "clock": "Cinder ROS Unix",
        "generation": "new",
    }
    db: Path = tmp_path / "world.db"
    accept_mount(db, accept_survey(db, None, world), "hallway", m)
    predicted: Estimate = predict(pose)
    columns: np.ndarray = np.array([[0.0], [0.0], [0.0], [0.001]])
    obs: Record = {
        "schema": "oasis.plane/1",
        "surface": "W0",
        "valid": True,
        "reasons": [],
        "sensor": "hallway",
        "frame": "ir",
        "calibration": "depth",
        "evidence": "fixture",
        "support": {
            "count": 10,
            "extent_m": [[0, 0, 0], [1, 0, 1]],
            "exposures_ns": [201, 204],
            "evidence": "fit",
        },
        "exposure_ns": 204,
        "normal": predicted.mean[:3].tolist(),
        "distance_m": predicted.mean[3] + 0.003,
        "factors": {"spatial": columns.tolist()},
        "covariance": (columns @ columns.T).tolist(),
        "unresolved": ["range scale"],
    } | m["stream"]["depth"]
    with pytest.raises(ValueError):
        observation(obs | {"covariance": (columns @ columns.T * 2).tolist()})
    with pytest.raises(ValueError):
        observation(obs | {"support": obs["support"] | {"exposures_ns": [204, 204]}})
    with authority(db, world) as owner:
        runtime: Evidence = Evidence(owner, 200)
        for t in [204, 205]:
            row: Record = {
                "revision": owner.revision,
                "camera": "hallway",
                "schema": "oasis.wall/1",
                "mount": m
                | {
                    "exposure_ns": t,
                    "observed_ns": t,
                    "receipt_ns": t + 1,
                    "until_ns": 220,
                    "support": str(t),
                },
                "plane": obs
                | {
                    "support": obs["support"] | {"exposures_ns": [201, t]},
                    "exposure_ns": t,
                },
                "disjoint_support": True,
                "same_ros_clock": True,
            }
            if t == 204:
                out: Record = runtime.consume(row, 206)
                assert out["innovation"]["mean"][2] == pytest.approx(-0.003)
                assert out["innovation"]["absolute_covariance"] is None
            else:
                with pytest.raises(ValueError, match="reused W0"):
                    runtime.consume(row, 207)


def test_ros_archive_without_graph(tmp_path: Path) -> None:
    from unittest.mock import MagicMock

    pytest.importorskip("rclpy")
    from oasis_perception.nodes.world_model import Coordinator
    from oasis_perception.nodes.world_model import message
    from oasis_perception.world.runtime import authority
    from rclpy.serialization import deserialize_message
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String

    world: Record = load(SCENE)
    m: Record = rail_mount(world)
    db: Path = tmp_path / "world.db"
    accept_mount(db, accept_survey(db, None, world), "station", m)
    node: MagicMock = MagicMock()
    node.get_clock.return_value.now.return_value.nanoseconds = 200
    node.create_publisher.side_effect = lambda *_: MagicMock()
    with authority(db, world) as owner:
        coordinator: Coordinator = Coordinator(node, owner)
        encoded: bytes = serialize_message(
            coordinator.geometry.publish.call_args.args[0]
        )
        geometry: Record = json.loads(deserialize_message(encoded, String).data)
        assert (
            geometry["revision"] == owner.revision and geometry["world"] == owner.world
        )
        assert not json.loads(coordinator.priors.publish.call_args.args[0].data)[
            "current"
        ]
        node.get_clock.return_value.now.return_value.nanoseconds = 300
        fresh: Record = m | {
            "exposure_ns": 210,
            "observed_ns": 210,
            "receipt_ns": 215,
            "until_ns": 310,
            "support": "exposure-210",
        }
        msg: String = message(
            {
                "schema": "oasis.visual/1",
                "revision": owner.revision,
                "camera": "station",
                "mount": fresh,
            }
        )
        coordinator.visual(msg)
        coordinator.visual(msg)
        coordinator.visual(String(data="bad json"))
        assert coordinator.observations.publish.call_count == 1
        assert (
            json.loads(coordinator.observations.publish.call_args.args[0].data)[
                "exposure_ns"
            ]
            == 210
        )
        assert replay(db)[0] == owner.revision


def test_shared_update_and_epoch_anchor(tmp_path: Path) -> None:
    from oasis_perception.world.runtime import authority
    from oasis_perception.world.update import residual

    world, m = fixture()
    m["limits"] = {"translation_m": 0.01, "angle_rad": 0.02, "max_age_ns": 50}

    def shot(t: int, x: float) -> Record:
        n: Record = deepcopy(m)
        key: str = f"sample/{t}"
        n.update(exposure_ns=t, observed_ns=t, receipt_ns=t + 1, support=key)
        n["sources"][key] = {"columns": 6, "kind": "measurement", "evidence": key}
        n["pose"]["mean"][0][3] = x
        n["pose"]["factors"][key] = (np.eye(6) * 0.002).tolist()
        return n

    db: Path = tmp_path / "archive.db"
    first: str = accept_mount(db, accept_survey(db, None, world), "a", shot(100, 0))
    decision: Record = {
        "schema": "oasis.accept/1",
        "action": "refine",
        "combine": True,
        "clock": "sim",
        "stamp_ns": 116,
        "evidence": "review",
        "reviewer": "test",
        "camera": "a",
        "parent": first,
        "mount": shot(105, 0.006),
    }
    with authority(db, world) as owner:
        second: str = owner.accept(decision)
        result: Record = owner.snapshot["mounts"]["a"]
        assert result["pose"]["mean"][0][3] == 0.006
        estimate: Estimate = Estimate.read(result["posterior"])
        assert estimate.mean[0, 3] == pytest.approx(0.003)
        np.testing.assert_allclose(
            estimate.cross(estimate), np.eye(6) * (0.01**2 + 0.002**2 / 2)
        )
    with authority(db, world) as owner:
        # Each individual step fits, but the cumulative motion leaves the epoch
        with pytest.raises(ValueError, match="Relocation"):
            owner.accept(decision | {"parent": second, "mount": shot(110, 0.012)})
    rng: np.random.Generator = np.random.default_rng(71)
    a, b = [
        Estimate(
            transform(rng.normal(size=3), rng.normal(size=3) * 0.12),
            {"test": rng.normal(size=(6, 1))},
        )
        for _ in range(2)
    ]
    h: float = 1e-6
    d: np.ndarray = (
        residual(moved(a, h), moved(b, h)).mean
        - residual(moved(a, -h), moved(b, -h)).mean
    ) / (2 * h)
    np.testing.assert_allclose(residual(a, b).factors["test"][:, 0], d, atol=1.0e-9)


def test_expiring_physical_parent(tmp_path: Path) -> None:
    from oasis_perception.world.runtime import authority

    world, m = fixture()
    world["frames"]["wall"].update(stamp_ns=90, clock="ROS", until_ns=106)
    m.update(
        world=digest(world),
        receipt_clock="ROS",
        limits={"max_age_ns": 20, "translation_m": 0.01, "angle_rad": 0.01},
    )
    m["stream"]["clock"] = "ROS"
    db: Path = tmp_path / "world.db"
    accept_mount(db, accept_survey(db, None, world), "a", m)
    with authority(db, world) as owner:
        fresh: Record = m | {
            "exposure_ns": 104,
            "observed_ns": 104,
            "receipt_ns": 105,
            "support": "new",
        }
        assert owner.deadline(fresh) == 106
        with pytest.raises(ValueError, match="Expired physical support"):
            owner.confirm(
                {"camera": "a", "mount": fresh, "revision": owner.revision}, 101, 107
            )


def test_single_writer_launch() -> None:
    import runpy
    from unittest.mock import patch

    pytest.importorskip("launch_ros")
    from oasis_perception.launch.perception_descriptions import PerceptionDescriptions

    generate = runpy.run_path(str(PACKAGE / "launch/perception_launch.py"))[
        "generate_launch_description"
    ]
    for host in ["oceanplatform", "satellite"]:
        with patch.dict(
            generate.__globals__,
            {"HOST_ID": host, "ZONE_ID": "test", "configure_fastdds": lambda: None},
        ), patch.object(PerceptionDescriptions, "add_perception_components"):
            actions = generate().entities
            assert sum(
                getattr(action, "node_executable", None) == "world_model"
                for action in actions
            ) == int(host == "oceanplatform")
