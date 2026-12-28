################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Frozen wall datum, survey conversions and frame-sensitive geometry."""

from hashlib import sha256
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest
from oasis_perception.train.archive import ObserverFrames
from oasis_perception.train.archive import lens_row
from oasis_perception.train.coordinates import BRICK_MM
from oasis_perception.train.coordinates import PLATE_MM
from oasis_perception.train.coordinates import RUNNING_HEIGHT_MM
from oasis_perception.train.coordinates import T0_FROM_LEVEL
from oasis_perception.train.coordinates import calibration
from oasis_perception.train.coordinates import from_archive
from oasis_perception.train.coordinates import rigid
from oasis_perception.train.coordinates import rotate_covariance
from oasis_perception.train.evidence import Trace
from oasis_perception.train.registration import Registration
from oasis_perception.train.track import Track


CONFIG: Path = Path(__file__).resolve().parents[1] / "config"


def test_physical_joint_and_level_heading() -> None:
    track: Track = Track(CONFIG / "track.npz")
    np.testing.assert_allclose(track.joints[:31, 0], np.arange(31) * 128, atol=1e-8)
    np.testing.assert_allclose(track.joints[:31, 1], 180, atol=1e-8)
    np.testing.assert_allclose(track.joint(0), track.joint(78))
    np.testing.assert_allclose(track.joint(1)[:3, 3], [128, 180, BRICK_MM])
    np.testing.assert_allclose(track.projection(0)[:3, 3], [0, 180, 0])
    assert track.joint(76)[2, 0] > 0
    assert track.joint(4)[2, 0] < 0
    for index in range(79):
        joint: np.ndarray = rigid(track.joint(index))
        foot: np.ndarray = rigid(track.projection(index))
        np.testing.assert_allclose(foot[:2, 3], joint[:2, 3])
        np.testing.assert_allclose(foot[2], [0, 0, 1, 0])
        assert foot[0, 0] * joint[1, 0] == pytest.approx(foot[1, 0] * joint[0, 0])
        if index not in (0, 78):
            np.testing.assert_allclose(foot, track.tabletop(index))
    with pytest.raises(IndexError):
        track.joint(79)


def test_outgoing_mount_spline_and_axle_chord() -> None:
    track: Track = Track(CONFIG / "track.npz")
    np.testing.assert_allclose(track.joints[:6, 2], [BRICK_MM] * 5 + [PLATE_MM])
    np.testing.assert_allclose(track.joints[30], [3840, 180, 0])
    np.testing.assert_allclose(track.joints[6:31, 2], 0)
    axes: np.ndarray = np.array([track.joint(i)[:3, 0] for i in range(79)])
    np.testing.assert_allclose(axes[:30, 1], 0, atol=1e-12)
    np.testing.assert_allclose(
        np.arctan2(axes[:6, 2], axes[:6, 0]),
        np.arctan([0, 0, 0, 0, -0.05, -0.025]),
        atol=1e-12,
    )
    # Positive inclination rotates the forward direction toward +Z.
    assert track.joint(76)[0, 2] < 0
    np.testing.assert_allclose(
        track.joint(1, incoming=True)[:3, :3], track.joint(0)[:3, :3]
    )
    # A left R40 starts tangent to the straight and turns through 22.5 degrees.
    np.testing.assert_allclose(axes[30], [1, 0, 0], atol=1e-12)
    end: np.ndarray = track.joint(31, incoming=True)
    assert np.arctan2(end[1, 0], end[0, 0]) == pytest.approx(np.pi / 8)
    yaw: np.ndarray = np.arctan2(
        track.plan_derivative[:, 1], track.plan_derivative[:, 0]
    )
    np.testing.assert_allclose(
        np.degrees(yaw[:3]), [-3.1816, 0.8533, -0.2287], atol=0.0001
    )
    assert track.pose(128)[2, 0] == pytest.approx(0)
    np.testing.assert_allclose(
        track.contacts(track.along),
        track.running_surface + track.contact_residual,
        atol=1e-10,
    )
    for i in range(79):
        lift: np.ndarray = track.running_surface[i] - track.joints[i]
        for incoming in (True, False):
            assert lift @ track.joint(i, incoming=incoming)[:3, 2] == pytest.approx(
                RUNNING_HEIGHT_MM
            )


def test_bridge_and_lateral_shift_do_not_reanchor_room(tmp_path: Path) -> None:
    baseline: Track = Track(CONFIG / "track.npz")
    data: dict[str, np.ndarray] = calibration(CONFIG / "track.npz", "track")
    data["joints"][[0, 78], 2] += 32
    data["joints"][[0, 78], 1] -= 4
    data["bank"][[0, 78]] = 0.04
    # Rebuild both adjacent pieces. Their old seam measurements expire.
    data["contact_residual"][[77, 0, 78, 1]] = 0
    np.savez(tmp_path / "raised.npz", allow_pickle=False, **data)
    raised: Track = Track(tmp_path / "raised.npz")
    assert raised.joint(0)[2, 0] < 0
    assert raised.joint(0)[2, 1] > 0
    assert raised.joint(0)[1, 0] > 0
    np.testing.assert_allclose(raised.joint(0)[:3, 3], [0, 176, 41.6])
    displacement: np.ndarray = raised.contacts(np.array([0.0]))[0] - raised.joints[0]
    # The approach follows the closing curve. Both
    # planes constrain the seam, including the new bank.
    np.testing.assert_allclose(displacement[:2], [0.01358907, 0.11181971], atol=1e-7)
    for incoming in (True, False):
        normal: np.ndarray = raised.joint(0, incoming=incoming)[:3, 2]
        assert normal @ displacement == pytest.approx(RUNNING_HEIGHT_MM)
    np.testing.assert_array_equal(raised.joint(0), raised.joint(78))
    np.testing.assert_array_equal(raised.tabletop(0), np.eye(4))
    np.testing.assert_array_equal(raised.tabletop(78), np.eye(4))
    np.testing.assert_array_equal(raised.tabletop(2), baseline.tabletop(2))
    np.testing.assert_array_equal(raised.joint(34), baseline.joint(34))
    np.testing.assert_array_equal(raised.hallway, baseline.hallway)
    np.testing.assert_array_equal(raised.from_survey, baseline.from_survey)
    before: Registration = Registration(CONFIG / "boxcar.npz", baseline)
    after: Registration = Registration(CONFIG / "boxcar.npz", raised)
    np.testing.assert_array_equal(before.tags, after.tags)
    np.testing.assert_array_equal(before.station, after.station)


def test_legacy_axes_cross_covariance_and_lens_round_trip() -> None:
    track: Track = Track(CONFIG / "track.npz")
    frame: np.ndarray = from_archive("WORLD", track.from_survey)
    rotation: np.ndarray = frame[:3, :3]
    assert np.linalg.norm(rotation - np.eye(3)) > 0.1
    np.testing.assert_allclose(from_archive("J1_base", frame)[:3, 3], [128, 180, 9.6])
    np.testing.assert_allclose(frame @ np.linalg.inv(frame), np.eye(4), atol=1e-12)
    rng: np.random.Generator = np.random.default_rng(78)
    factor: np.ndarray = rng.normal(size=(6, 6))
    cov: np.ndarray = factor @ factor.T
    converted: np.ndarray = rotate_covariance(cov, rotation)
    np.testing.assert_allclose(
        rotate_covariance(converted, rotation.T), cov, atol=1e-12
    )
    optical: np.ndarray = track.hallway @ T0_FROM_LEVEL
    optical[:3, 3] *= 0.001
    old: np.ndarray = np.r_[
        track.k.ravel(), track.d.ravel(), optical.ravel(), cov.ravel()
    ]
    row: str = (
        "1 1797657163053068069 lens 22 2 22 "
        + "0" * 78
        + " 0 "
        + " ".join(map(str, old))
    )
    new: str = lens_row(row, "v2-print", track)
    assert lens_row(new, "v3", track) == new
    assert new.split()[:22] == row.split()[:22]
    result: np.ndarray = np.array(new.split()[22:38], dtype=float).reshape(4, 4)
    result[:3, 3] *= 1000
    np.testing.assert_allclose(result, track.hallway, atol=1e-10)
    np.testing.assert_allclose(np.array(new.split()[38:-1], float), converted.ravel())
    rounded: list[str] = row.split()
    rounded[34:38] = ["8.33e-16", "5.2e-18", "-4.16e-16", "0.9999999999999982"]
    assert lens_row(" ".join(rounded), "v2-print", track) == new
    rounded[34] = "1e-8"
    with pytest.raises(ValueError):
        lens_row(" ".join(rounded), "v2-print", track)
    invalid: list[str] = new.split()
    invalid[34] = "8.33e-16"
    with pytest.raises(ValueError):
        lens_row(" ".join(invalid), "v3", track)
    level: str = lens_row(row, "v2-level", track)
    np.testing.assert_allclose(np.array(level.split()[38:-1], float), cov.ravel())
    with pytest.raises(ValueError):
        lens_row(new, "v2-level", track)
    with pytest.raises(ValueError):
        lens_row(row, "v3", track)


def test_observer_sidecar_frames() -> None:
    track: Track = Track(CONFIG / "track.npz")
    rig: Registration = Registration(CONFIG / "boxcar.npz", track)
    nominal: np.ndarray = np.linalg.inv(track.hallway)
    nominal[:3, 3] *= 0.001
    for schema, frame, old in (
        (1, "world", "WORLD"),
        (2, "J1_base", "J1_base"),
        (3, "T0", "T0"),
    ):
        event: Trace = {
            "event": "calibration",
            "schema": schema,
            "hashes": {
                name: sha256((CONFIG / name).read_bytes()).hexdigest()
                for name in ("track.npz", "boxcar.npz")
            },
            "station": (
                rig.station @ T0_FROM_LEVEL if schema < 3 else rig.station
            ).tolist(),
        }
        if schema == 3:
            event["hashes"]["landmarks"] = sha256(
                (CONFIG / "room.json").read_bytes()
            ).hexdigest()
        if schema > 1:
            event["frame"] = frame
        reader: ObserverFrames = ObserverFrames(event, CONFIG)
        np.testing.assert_allclose(reader.station, rig.station, atol=1e-10)
        transform: np.ndarray = from_archive(old, track.from_survey).copy()
        np.testing.assert_allclose(
            reader.optical(track.hallway @ transform), track.hallway, atol=1e-10
        )
        transform[:3, 3] *= 0.001
        pose, covariance = reader.pose(
            frame, np.linalg.inv(transform) @ nominal, np.eye(6)
        )
        np.testing.assert_allclose(pose, nominal, atol=1e-10)
        np.testing.assert_allclose(covariance, np.eye(6), atol=1e-10)
        with pytest.raises(ValueError):
            reader.pose("unregistered", nominal, np.eye(6))
        event["hashes"]["track.npz"] = "unknown"
        with pytest.raises(ValueError):
            ObserverFrames(event, CONFIG)


def test_reject_ambiguous_calibration(tmp_path: Path) -> None:
    data: dict[str, np.ndarray] = calibration(CONFIG / "track.npz", "track")
    for frame in ("J1_base", "J1", "WORLD", ""):
        data["frame"] = np.array(frame)
        np.savez(tmp_path / "wrong.npz", allow_pickle=False, **data)
        with pytest.raises(ValueError):
            Track(tmp_path / "wrong.npz")
    np.savez(tmp_path / "unknown.npz", world=np.eye(4))
    with pytest.raises(ValueError):
        Track(tmp_path / "unknown.npz")
    with pytest.raises(ValueError):
        calibration(CONFIG / "boxcar.npz", "boxcar", np.eye(4))
    with pytest.raises(ValueError):
        from_archive("world", np.eye(4))


def test_native_t0_survey_agrees_with_python() -> None:
    file: Path = CONFIG.parents[1] / "oasis_visualization/config/train.yml.gz"
    if not file.exists():
        pytest.skip("Native scene package unavailable")
    track: Track = Track(CONFIG / "track.npz")
    rig: Registration = Registration(CONFIG / "boxcar.npz", track)
    scene: cv.FileStorage = cv.FileStorage(str(file), cv.FILE_STORAGE_READ)
    try:
        assert scene.getNode("frame").string() == "T0"
        assert scene.getNode("datum").string() == "wall-180mm"
        rails: np.ndarray = scene.getNode("rails").mat()
        np.testing.assert_allclose(rails[:, 0] * 1000, track.along)
        np.testing.assert_allclose(rails[:, 1:4] * 1000, track.joints)
        np.testing.assert_allclose(rails[:, 4:6], track.plan_derivative)
        np.testing.assert_allclose(rails[:, 6], track.bank)
        assert scene.getNode("joint_origin").string() == "underside"
        np.testing.assert_allclose(rails[:, 7], track.turn)
        np.testing.assert_allclose(
            scene.getNode("contact_residual").mat() * 1000, track.contact_residual
        )
        matrix: np.ndarray = scene.getNode("contact_covariance").mat()
        assert matrix.shape == (237, 237)
        np.testing.assert_allclose(matrix[:3], matrix[-3:], atol=1e-13)
        assert np.linalg.eigvalsh(matrix)[0] > -1e-12
        for i in range(79):
            np.testing.assert_allclose(
                matrix[3 * i : 3 * i + 3, 3 * i : 3 * i + 3] * 1e6,
                track.covariance[i],
                atol=1e-8,
            )
        np.testing.assert_allclose(
            scene.getNode("tags").mat() * 1000, rig.tags.reshape(-1, 3)
        )
        for name, expected in (
            ("hallway", track.hallway),
            ("station", np.linalg.inv(rig.station)),
            ("from_print", track.from_survey),
        ):
            pose: np.ndarray = scene.getNode(name).mat()
            pose[:3, 3] *= 1000
            np.testing.assert_allclose(pose, expected, atol=1e-10)
    finally:
        scene.release()
