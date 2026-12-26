################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check exterior landmarks and depth ordering in the surveyed frame."""

from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.motion.geometry import TRACK_MM
from oasis_perception.train.model import SILVER
from oasis_perception.train.model import YELLOW
from oasis_perception.train.model import Face
from oasis_perception.train.model import boxcar
from oasis_perception.train.registration import project
from oasis_perception.train.renderer import CarRenderer
from oasis_perception.train.track import Track


def test_native_scene_matches_mesh_and_station_depth_in_metres() -> None:
    # The ROS package can also be tested in a workspace without visualization
    scene: Path = (
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    if not scene.exists():
        import pytest

        pytest.skip("Native train scene unavailable in this workspace")
    data: cv.FileStorage = cv.FileStorage(str(scene), cv.FILE_STORAGE_READ)
    try:
        # Use the direct Station fit for the perpendicular distance from
        # the print to the wheel contact at J1. The room-wide tag bundle has its own residual.
        track: Track = Track(Path(__file__).resolve().parents[1] / "config/track.npz")
        contact: np.ndarray = np.eye(4)
        contact[:3, 3] = track.contacts(track.along[1:2])[0] * 0.001
        board_from_contact: np.ndarray = np.linalg.solve(
            data.getNode("station_from_board").mat(),
            np.linalg.solve(data.getNode("station").mat(), contact),
        )
        # The side-view depth is rounded to the nearest tenth of a mm
        assert abs(1000 * board_from_contact[2, 3] - TRACK_MM) <= 0.05
        mesh: list[Face] = boxcar()
        np.testing.assert_array_equal(
            data.getNode("faces").mat(), [[len(p), *c] for p, c in mesh]
        )
        np.testing.assert_allclose(
            data.getNode("vertices").mat(),
            np.vstack([p for p, _ in mesh]) * 0.001,
            atol=1e-12,
            rtol=0,
        )
    finally:
        data.release()


def test_stud_grid_and_running_surfaces() -> None:
    mesh: list[Face] = boxcar()
    studs: list[tuple[int, int]] = []
    for p, color in mesh:
        normal: np.ndarray = np.cross(p[1] - p[0], p[2] - p[0])
        assert np.linalg.norm(normal) > 1e-8
        assert np.max(np.abs((p - p[0]) @ normal)) < 1e-7
        if color == YELLOW and np.allclose(p[:, 2], 125.0):
            studs.append((round(p[:, 0].mean()), round(p[:, 1].mean())))
    # Two transverse rows are occupied by the eight lifting platform sockets
    assert sorted(studs) == [
        (x, y) for x in range(3, 159, 8) if x not in (59, 99) for y in (-12, -4, 4, 12)
    ]
    tread: np.ndarray = np.vstack([p for p, c in mesh if c == SILVER])
    contacts: np.ndarray = tread[np.isclose(tread[:, 2], 0)]
    np.testing.assert_array_equal(np.unique(contacts[:, 0].round(5)), [0, 48, 124, 148])
    np.testing.assert_allclose(np.unique(contacts[:, 1]), [-22, -18, 18, 22])


def _view(eye: tuple[float, float, float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    forward: np.ndarray = np.subtract([79.0, 0, 72], eye)
    forward /= np.linalg.norm(forward)
    right: np.ndarray = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    pose: np.ndarray = np.eye(4)
    pose[:3, :3] = [right, np.cross(forward, right), forward]
    pose[:3, 3] = -pose[:3, :3] @ eye
    k: np.ndarray = np.array([[1250, 0, 400], [0, 1250, 300], [0, 0, 1]])
    image: np.ndarray = np.zeros((600, 800, 3), np.uint8)
    CarRenderer().draw(image, pose, k)
    return image, pose, k


def test_meter_and_two_lamps_survive_oblique_projection() -> None:
    # The lamps are farther from this camera than the middle of their wall
    image, pose, k = _view((-130, -310, 130))
    points: np.ndarray = np.array(
        [[123, -18.9, 57.6], [135, -18.5, 58.8], [147, -18.9, 57.6]]
    )
    uv: np.ndarray = np.rint(project(pose, k, points)).astype(int)
    red, white, green = image[uv[:, 1], uv[:, 0]].astype(int)
    assert red[2] > 3 * red[1]
    assert min(white) > 65
    assert green[1] > 3 * green[2]


def test_red_grilles_only_at_rear_and_lifting_eye_is_open() -> None:
    for x, red in ((-350, True), (508, False)):
        image, pose, k = _view((x, 0, 72))
        end: float = -3 if red else 159.2
        for z in (57.6, 105.6):
            u, v = np.rint(project(pose, k, np.array([[end, 3, z]]))[0]).astype(int)
            pixel: np.ndarray = image[v, u].astype(int)
            assert bool(pixel[2] > 3 * pixel[1]) == red
    image, pose, k = _view((79, 400, 72))
    u, v = np.rint(project(pose, k, np.array([[79, 0, 144.2]]))[0]).astype(int)
    assert not image[v, u].any()
    assert image[v, u + 10].any()
