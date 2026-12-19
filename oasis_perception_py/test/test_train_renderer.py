################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Geometric, gate and overlay tests using the surveyed car."""

from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import Side
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.registration import project
from oasis_perception.train.renderer import CarRenderer
from oasis_perception.train.renderer import draw_person
from oasis_perception.train.renderer import draw_tags
from oasis_perception.train.timing import StationGate


def rig() -> Registration:
    return Registration(Path(__file__).parents[1] / "config/boxcar.npz")


def test_gate_requires_live_station_and_rejects_reordered_positives() -> None:
    gate: StationGate = StationGate()
    t: int = 2_000_000_000
    sample: Side = Side(0.0, np.zeros((1, 1)))
    assert gate.match(t, t) is None
    gate.update(t, sample)
    assert gate.match(t, t + 90_000_000) is sample
    assert gate.match(t + 101_000_000, t + 110_000_000) is None
    assert gate.match(t, t + 467_000_000) is None
    assert gate.match(t, t - 1) is None
    gate.update(t + 10, None)
    gate.update(t + 5, sample)
    assert gate.match(t + 10, t + 30) is None


def test_survey_recovers_camera_and_refuses_one_tag() -> None:
    survey: Registration = rig()
    k: np.ndarray = np.array([[690.0, 0, 960], [0, 689.0, 550], [0, 0, 1]])
    camera: np.ndarray = np.eye(4)
    camera[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    camera[:3, 3] = [200, 30, 500]
    points: dict[int, np.ndarray] = {
        i: project(camera, k, survey.tags[i]) for i in [0, 2, 3, 4, 7]
    }
    estimated = camera_pose(survey.tags, points, k)
    assert estimated is not None
    np.testing.assert_allclose(camera, estimated, atol=1e-4)
    assert camera_pose(survey.tags, {0: points[0]}, k) is None
    del points[0]
    assert camera_pose(survey.tags, points, k) is None


def test_reject_blank_and_stripe_only_station() -> None:
    survey: Registration = rig()
    blank: np.ndarray = np.zeros((480, 640), np.uint8)
    assert survey.locate(blank) is None
    assert survey.locate(blank[:240]) is None
    # Render the station panel on a synthetic sampling lattice
    h, w = survey.side.shape
    x, y = np.meshgrid(np.arange(w + 4 * survey.margin), np.arange(h))
    survey.side_uv = np.stack([x, y], axis=-1)
    blank[:h, 90 : 90 + w] = survey.side.mean(axis=1, keepdims=True)
    assert survey.locate(blank) is None
    blank[:h, 90 : 90 + w] = survey.side
    car = survey.locate(blank)
    assert car is not None and car.travel == 10.0


def test_falcon_rejects_missing_car_and_draws_all_layers() -> None:
    survey: Registration = rig()
    camera: np.ndarray = np.eye(4)
    camera[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    camera[:3, 3] = [0, 100, 900]
    image: np.ndarray = np.zeros((540, 960, 3), np.uint8)
    k: np.ndarray = np.array([[500.0, 0, 480], [0, 500.0, 270], [0, 0, 1]])
    assert (
        survey.fuse(
            Side(0, survey.side),
            image[:, :, 2],
            k,
            camera @ np.linalg.inv(survey.track),
        )
        is None
    )
    CarRenderer().draw(image, camera, k)
    assert np.any(image[200:340, 460:500])
    assert not np.any(image[:100])
    draw_tags(image, {0: np.array([[35, 90], [90, 90], [90, 35], [35, 35]])})
    assert image[92, 35].any()
    for x in (0.2, 0.8):
        draw_person(
            image,
            [
                np.full((33, 2), [x, 0.5]),
                np.empty((0, 2)),
                np.empty((0, 2)),
                np.empty((0, 2)),
            ],
        )
        assert image[270, int(x * 960)].any()
    assert cv.countNonZero(image[:10, :10, 0]) == 0


def test_ros_gate_blocks_broadcast_on_loss() -> None:
    from unittest.mock import patch

    import rclpy
    from oasis_perception.nodes import train_renderer as node
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header

    share: Path = Path(__file__).parents[1]
    # No executor or sensor traffic. Mock all three output paths together
    with patch.object(
        node, "get_package_share_directory", return_value=str(share)
    ), rclpy.init(args=[]):
        renderer: node.TrainRenderer = node.TrainRenderer()
        try:
            t: int = renderer.get_clock().now().nanoseconds
            info: CameraInfo = CameraInfo()
            image: np.ndarray = np.zeros((480, 640, 3), np.uint8)
            sample: Side = Side(0.0, renderer.rig.side)
            with patch.object(
                node, "camera_pose", return_value=np.eye(4)
            ), patch.object(renderer.rig, "fuse", return_value=np.eye(4)), patch.object(
                renderer.mesh, "draw"
            ) as mesh, patch.object(
                renderer, "broadcast"
            ) as emit:
                renderer.localize(Header(), t, image, {}, info)
                emit.assert_not_called()
                renderer.gate.update(t, sample)
                renderer.localize(Header(), t, image, {}, info)
                assert emit.call_count == mesh.call_count == 1
                renderer.gate.update(t + 1, None)
                renderer.localize(Header(), t + 1, image, {}, info)
                assert emit.call_count == mesh.call_count == 1
        finally:
            renderer.destroy_node()


def test_delayed_tags_still_require_current_station() -> None:
    gate: StationGate = StationGate()
    sample: Side = Side(0.0, np.zeros((1, 1)))
    t: int = 1_000_000_000
    gate.update(t, sample)
    assert gate.match(t, t + 510_000_000) is None
    gate.update(t + 450_000_000, sample)
    assert gate.match(t, t + 510_000_000) is sample
    assert gate.match(t, t + 651_000_000) is None
    gate.update(t + 470_000_000, None)
    assert gate.match(t, t + 510_000_000) is None


def test_attitude_noise_motion_loss_and_yaw_wrap() -> None:
    from oasis_perception.train.attitude import AttitudeFilter

    smooth: AttitudeFilter = AttitudeFilter()
    rng: np.random.Generator = np.random.default_rng(7)
    output: list[np.ndarray] = []
    t: int = 0
    for noise in rng.normal(0, np.deg2rad(0.45), (180, 3)):
        t += 70_000_000
        output.append(smooth.update(t, 0.0, cv.Rodrigues(noise)[0]))
    angles: np.ndarray = np.array([cv.Rodrigues(rot)[0].ravel() for rot in output[30:]])
    assert np.rad2deg(angles.std(axis=0)).max() < 0.2
    turn: np.ndarray = cv.Rodrigues(np.deg2rad([0.0, 0.0, 8.0]))[0]
    for _ in range(5):
        t += 70_000_000
        latest: np.ndarray = smooth.update(t, 0.0, turn)
    assert np.linalg.norm(cv.Rodrigues(latest.T @ turn)[0]) < np.deg2rad(1.1)
    np.testing.assert_allclose(smooth.update(t + 70_000_000, 5.0, np.eye(3)), np.eye(3))
    smooth.reset()
    for angle in (179.85, -179.85):
        t += 100_000_000
        wrapped: np.ndarray = smooth.update(
            t, 5.0, cv.Rodrigues(np.deg2rad([0.0, 0.0, angle]))[0]
        )
        assert wrapped[0, 0] < -0.99
    np.testing.assert_allclose(smooth.update(t + 600_000_000, 5.0, turn), turn)


def test_tag_uses_only_data_cells_and_preserves_printed_frame() -> None:
    from oasis_perception.train.renderer import TURQUOISE

    # WORLD, decoded bottom-left first. Check against the actual print.
    quad: np.ndarray = np.array([[64, 144], [144, 144], [144, 64], [64, 64]], float)
    ink: np.ndarray = np.random.default_rng(17).integers(
        15, 52, (180, 180, 3), np.uint8
    )
    image: np.ndarray = ink.copy()
    draw_tags(image, {0: quad})
    expected: np.ndarray = np.array(
        [
            [1, 1, 0, 1, 0, 1],
            [0, 1, 1, 1, 0, 1],
            [0, 1, 1, 0, 0, 0],
            [1, 0, 1, 0, 0, 0],
            [0, 1, 0, 1, 1, 0],
            [0, 0, 0, 1, 0, 0],
        ]
    )
    np.testing.assert_array_equal(image[79:134:10, 79:134:10, 0], 255 * expected)
    y, x = np.indices(image.shape[:2])
    radius: np.ndarray = np.maximum(abs(x - 104), abs(y - 104))
    border: np.ndarray = (radius > 30) & (radius <= 40)
    np.testing.assert_array_equal(image[border], ink[border])
    np.testing.assert_array_equal(image[104, 62], TURQUOISE)
