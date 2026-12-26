################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Room graph, registration, and sparse configuration round trips."""

import json
import sys
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest
from oasis_perception.spatial import Placement
from oasis_perception.spatial import Room
from oasis_perception.spatial import Spec
from oasis_perception.spatial import observed_object
from oasis_perception.spatial import refine_object
from oasis_perception.spatial import transform
from oasis_perception.train.landmarks import Layout
from oasis_perception.train.landmarks import main
from oasis_perception.train.landmarks import resolve
from oasis_perception.train.landmarks import station_board
from oasis_perception.train.registration import Registration
from oasis_perception.train.renderer import draw_tags
from oasis_perception.train.track import Track


CONFIG: Path = Path(__file__).resolve().parents[1] / "config"
SURVEY: Path = CONFIG.parents[1] / "oasis_visualization/config/train.yml.gz"


def room_config() -> Spec:
    config: Spec = json.loads((CONFIG / "room.json").read_text())
    config["objects"].update(
        {
            "cupboard": {
                "category": "repositionable",
                "xyz_m": [1.0, 2.0, 3.0],
                "sigma": [0.01, 0, 0, 0, 0, 0.02],
            },
            "door": {
                "parent": "cupboard",
                "category": "movable",
                "hinge": {
                    "axis": [0, 0, 1],
                    "pivot_m": [0.1, 0, 0],
                    "angle_rad": np.pi / 2,
                    "sigma_rad": 0.01,
                },
            },
        }
    )
    config["surfaces"].update(
        {
            "angled": {"xyz_m": [1.0, 0.0, 0.0], "rvec_rad": [0, 1.49, 0.02]},
            "front": {"parent": "cupboard", "rvec_rad": [0.1, 0, 0.3]},
            "panel": {"parent": "door"},
        }
    )
    return config


def test_far_wall_and_flush_tag() -> None:
    config: Spec = room_config()
    room: Room = Room(config)
    wall: Placement | None = room.frame("W1")
    assert wall and wall.reference
    track: Track = Track(CONFIG / "track.npz")
    end_x: float = track.joint(30)[0, 3] / 1000
    np.testing.assert_allclose(wall.matrix[:3, 3], [end_x + 0.580, 0, 0])
    np.testing.assert_allclose(
        wall.matrix[:3, :3], [[0, 0, -1], [-1, 0, 0], [0, 1, 0]], atol=1e-15
    )
    fs: cv.FileStorage = cv.FileStorage(str(SURVEY), cv.FILE_STORAGE_READ)
    try:
        survey: Layout = Layout.read(fs)
    finally:
        fs.release()
    layout: Layout = resolve(config, survey)
    assert layout.w1_plane is not None and survey.w1_plane is not None
    np.testing.assert_allclose(layout.w1_plane, [[-1, 0, 0, 4.42]], atol=1e-15)
    np.testing.assert_allclose(layout.w1_plane, survey.w1_plane)
    bare: Layout = resolve(config | {"landmarks": []}, survey)
    legacy: Layout = resolve(config | {"landmarks": [], "surfaces": {}}, survey)
    assert legacy.w1_plane is None
    assert bare.w1_plane is not None
    np.testing.assert_array_equal(bare.w1_plane, layout.w1_plane)
    slot: int = next(
        i
        for i, t in enumerate(layout.records)
        if (t["family"], t["id"]) == ("tag36h11", 2)
    )
    assert layout.records[slot]["surface"] == survey.records[slot]["surface"] == "W1"
    quad: np.ndarray = layout.physical[slot]
    np.testing.assert_allclose(quad[:, 0], 4.420, rtol=0, atol=1e-14)
    np.testing.assert_allclose(
        quad.mean(axis=0)[1:], survey.optical[slot].mean(axis=0)[1:]
    )
    assert np.cross(quad[1] - quad[0], quad[3] - quad[0])[0] < 0
    np.testing.assert_allclose(quad, survey.physical[slot])
    assert not np.allclose(quad, survey.optical[slot])
    np.testing.assert_array_equal(layout.optical, survey.optical)
    np.testing.assert_array_equal(layout.hallway, survey.hallway)


def test_rigid_graph_relocation_and_uncertainty() -> None:
    config: Spec = room_config()
    room: Room = Room(config)
    mark: Spec = {
        "surface": "W0",
        "u_m": -0.1,
        "v_m": 0.3,
        "standoff_m": 0.02,
        "rotation_deg": 90,
    }
    first: Placement | None = room.place(mark, "a")
    assert first
    np.testing.assert_allclose(first.matrix[:3, 3], [0.1, 0.02, 0.3])
    np.testing.assert_allclose(first.matrix[:3, 0], [0, 0, 1], atol=1e-12)
    np.testing.assert_allclose(first.matrix[:3, 2], [0, 1, 0])
    assert room.candidates(first, 0.021, 0.05) == ["W0"]
    second: Placement | None = room.place(mark | {"surface": "angled"}, "b")
    assert second
    np.testing.assert_allclose(
        second.matrix,
        transform([1, 0, 0], [0, 1.49, 0.02])
        @ transform([-0.1, 0.3, 0.02], [0, 0, np.pi / 2]),
    )
    tag: Spec = mark | {"surface": "front"}
    left: Placement | None = room.place(tag, "left")
    right: Placement | None = room.place(tag | {"u_m": 0.2}, "right")
    assert left and right
    assert left.cross(right)[5, 5] == pytest.approx(0.02**2)
    assert abs(left.covariance[0, 5]) > 1e-5
    np.testing.assert_allclose(left.inverse().compose(right).covariance, 0, atol=1e-20)
    relocated: Placement | None = room.place(
        tag, "left", {"cupboard": Placement(transform([2, 2, 3], [0] * 3), 101)}
    )
    assert relocated and relocated.stamp_ns == 101
    np.testing.assert_allclose(relocated.matrix[:3, 3] - left.matrix[:3, 3], [1, 0, 0])
    assert room.place(tag | {"surface": "panel"}, "door") is None
    config["objects"]["door"]["stamp_ns"] = 123
    door: Placement | None = Room(config).place(
        {"surface": "panel", "u_m": 0.4, "v_m": 0}, "print"
    )
    assert door and not door.reference and door.stamp_ns == 123
    np.testing.assert_allclose(door.matrix[:3, 3], [1.1, 2.3, 3])
    assert door.covariance[5, 5] == pytest.approx(0.02**2 + 0.01**2)
    config["objects"]["cupboard"].pop("xyz_m")
    assert Room(config).frame("panel") is None


def test_pose_evidence_independence_and_validation() -> None:
    camera: Placement = Placement(np.eye(4), 101, {"camera": np.eye(6) * 0.02})
    detection: Placement = Placement(transform([0, 0, 2], [0] * 3), 101)
    mount: Placement = Placement(transform([0.2, 0, 0], [0] * 3))
    obj: Placement = observed_object(camera, detection, mount, {"architecture"}, "TV")
    assert not obj.reference and obj.stamp_ns == 101
    assert obj.covariance[0, 0] > 0.02**2
    np.testing.assert_allclose(obj.matrix[:3, 3], [-0.2, 0, 2])
    with pytest.raises(ValueError):
        observed_object(camera, detection, mount, {"TV"}, "TV")
    with pytest.raises(ValueError):
        observed_object(camera, Placement(np.eye(4), 102), mount, set(), "TV")
    for parent in ("unknown", "door"):
        config: Spec = room_config()
        config["objects"]["cupboard"]["parent"] = parent
        with pytest.raises(ValueError):
            Room(config)
    room: Room = Room(room_config())
    with pytest.raises(ValueError):
        room.place({"surface": "front", "xyz_m": [0, 0, 0]}, "bad")
    with pytest.raises(ValueError):
        room.place({"surface": "cupboard"}, "bad")
    board: Placement = station_board(
        room_config()
        | {
            "checkerboard": {
                "width_m": 0.225,
                "height_m": 0.175,
                "surface": "front",
                "u_m": 0.4,
                "v_m": 0,
            }
        },
        np.eye(4),
    )
    assert board.reference and board.covariance[5, 5] > 0


def test_variable_landmark_pipeline(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    config: Spec = room_config()
    config["landmarks"].pop(1)
    print42: Spec = {
        "family": "tag36h11",
        "id": 42,
        "size_m": 0.15,
        "surface": "W0",
        "u_m": -2.0,
        "v_m": 0.4,
        "rotation_deg": 10,
    }
    config["landmarks"] += [
        print42,
        print42 | {"id": 10, "u_m": -1.5},
        print42 | {"family": "tag25h9", "id": 10, "u_m": -1.0, "rotation_deg": 0},
        print42 | {"id": 73, "surface": "panel"},
        {
            "family": "tag36h11",
            "id": 99,
            "size_m": 0.1,
            "xyz_m": [0.47, 0.01, 0.4],
            "rvec_rad": [-1.4, 0, 0],  # Visible face toward the test camera
        },
    ]
    config["landmarks"].reverse()
    source: Path = tmp_path / "room.json"
    target: Path = tmp_path / "landmarks.yml.gz"
    source.write_text(json.dumps(config))
    monkeypatch.setattr(
        sys, "argv", ["landmarks", str(source), str(SURVEY), str(target)]
    )
    main()
    monkeypatch.setenv("OASIS_LANDMARKS", str(target))
    rig: Registration = Registration(CONFIG / "boxcar.npz", Track(CONFIG / "track.npz"))
    assert len(rig.records) == 14
    assert not any(("tag36h11", i) in rig.slots for i in (1, 7, 73))
    assert rig.records[rig.slots[("tag36h11", 99)]]["surface"] == ""
    assert rig.slots[("tag36h11", 10)] != rig.slots[("tag25h9", 10)]
    k: np.ndarray = np.array([[800.0, 0, 950], [0, 800, 500], [0, 0, 1]])
    pose: np.ndarray = transform([1400, 500, 2800], [0, 0, 0])
    pose[:3, :3] = np.array([[-1, 0, 0], [0, 0, -1], [0, -1, 0]])
    quads: dict[tuple[str, int], np.ndarray] = {}
    for identity in (
        ("tag36h11", 10),
        ("tag36h11", 42),
        ("tag25h9", 10),
        ("tag36h11", 99),
    ):
        corners: np.ndarray = rig.tags[rig.slots[identity]]
        uv: np.ndarray = (corners @ pose[:3, :3].T + pose[:3, 3]) @ k.T
        quads[identity] = uv[:, :2] / uv[:, 2:]
    image: np.ndarray = np.zeros((1080, 1920, 3), np.uint8)
    draw_tags(image, quads)
    assert image.any()
    quads[("tag36h11", 73)] = np.zeros((4, 2))
    fit: np.ndarray | None = rig.fit(quads, k)
    assert fit is not None
    np.testing.assert_allclose(fit, pose, atol=1e-4)
    fs: cv.FileStorage = cv.FileStorage(str(SURVEY), cv.FILE_STORAGE_READ)
    survey: Layout = Layout.read(fs)
    fs.release()
    slot: int = rig.slots[("tag36h11", 42)]
    print42.update(u_m=-2.1, rotation_deg=100)
    updated: Layout = resolve(config, survey)
    np.testing.assert_allclose(updated.physical[slot].mean(axis=0), [2.1, 0, 0.4])
    old: np.ndarray = rig.tags[slot]
    new: np.ndarray = updated.physical[slot]
    assert abs((old[1] - old[0]) @ (new[1] - new[0])) < 1e-9
    config["landmarks"].append(print42 | {"family": "36h11"})
    with pytest.raises(ValueError, match="Duplicate"):
        resolve(config, survey)
    config["landmarks"] = [
        {
            "id": 0,
            "family": "tag36h11",
            "surface": "W1",
            "survey": True,
            "status": "confirmed",
        }
    ]
    with pytest.raises(ValueError, match="disagrees"):
        resolve(config, survey)
    assert resolve(config | {"landmarks": []}, survey).physical.shape == (0, 4, 3)


def test_joint_object_refinement_retains_shared_camera_error() -> None:
    common: np.ndarray = np.eye(6) * 0.02
    observations: list[Placement] = [
        Placement(
            transform([1 + d, 0, 0], [0, 0, d]),
            123,
            {"shared": common, str(d): np.eye(6) * 0.01},
            False,
        )
        for d in [-0.005, 0.005]
    ]
    fitted, residuals = refine_object(observations)
    np.testing.assert_allclose(fitted.matrix, transform([1, 0, 0], [0] * 3), atol=1e-9)
    np.testing.assert_allclose(fitted.covariance, np.eye(6) * (0.02**2 + 0.01**2 / 2))
    np.testing.assert_allclose(residuals[:, 0], [-0.005, 0.005])
    assert not fitted.reference
    with pytest.raises(ValueError):
        refine_object(observations * 2)


def test_shared_surface_rotation_reaches_map_cross_covariance() -> None:
    config: Spec = room_config()
    config["landmarks"] = [
        {
            "family": "tag36h11",
            "id": i,
            "surface": "front",
            "u_m": i / 100,
            "v_m": 0.3,
            "size_m": 0.15,
        }
        for i in (10, 42)
    ]
    fs: cv.FileStorage = cv.FileStorage(str(SURVEY), cv.FILE_STORAGE_READ)
    survey: Layout = Layout.read(fs)
    fs.release()
    layout: Layout = resolve(config, survey)
    assert layout.poses is not None
    assert layout.poses[5, 11] == pytest.approx(0.02**2)
    assert abs(layout.poses[0, 11]) > 1e-5
    np.testing.assert_allclose(layout.poses[:3, 6:9], layout.covariance[:3, 3:])
