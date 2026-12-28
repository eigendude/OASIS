################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
from oasis_perception.cli.boxcar_motion_cli import measure
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.boxcar import side_edge


def calibration() -> tuple[dict[str, Any], np.ndarray]:
    # 25 mm at 500 mm in front of a 500 px focal length camera gives 25 px
    camera: dict[str, Any] = {
        "model": "plumb_bob",
        "width": 640,
        "height": 480,
        "d": [0.0] * 5,
        "k": [500, 0, 320, 0, 500, 240, 0, 0, 1],
        "r": np.eye(3).flatten().tolist(),
        "p": [500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0],
    }
    image: np.ndarray = np.full((480, 640, 3), 160, np.uint8)
    for y in range(7):
        for x in range(9):
            if (x + y) % 2 == 0:
                image[153 + 25 * y : 178 + 25 * y, 208 + 25 * x : 233 + 25 * x] = 0
    return camera, image


def test_plane_depth_and_sign() -> None:
    camera, board = calibration()
    view: SideView = SideView.calibrate(camera, board)
    # The left column center is 100 mm from the origin. Its ray reaches
    # the surveyed J1 plane after 156.5 mm of the 500 mm to the lens.
    assert view.left_cell_at_track() == pytest.approx(-68.7, abs=1)
    assert view.face_mm == pytest.approx(172.5)
    assert view.horizontal_mm(380) - view.horizontal_mm(330) == pytest.approx(
        32.75, abs=0.25
    )
    view = SideView.calibrate(camera, board, 200)
    assert view.board_mm == pytest.approx(500, abs=2)
    assert view.horizontal_mm(380) - view.horizontal_mm(330) == pytest.approx(
        30, abs=0.25
    )
    with pytest.raises(ValueError):
        SideView.calibrate(camera, board, 550)
    with pytest.raises(ValueError):
        SideView.calibrate(camera, np.zeros_like(board))
    with pytest.raises(ValueError):
        view.rectify(board[1:])


@pytest.mark.parametrize("color", [(0, 90, 95), (5, 2, 68), (4, 92, 2)])
def test_led_cast_and_partial_exit(color: tuple[int, int, int]) -> None:
    frame: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    for x in (478, 420, 116):
        frame[:] = 0
        frame[270:400, max(0, x - 330) : x] = color
        assert side_edge(frame) is None
        frame[327:350, :] = 0
        assert side_edge(frame) in (x - 1, x)
    frame[:, 520:] = frame[:, :120]
    assert side_edge(frame) is None


def test_missing_measurements_and_timing(tmp_path: Path) -> None:
    camera, board = calibration()
    assert cv2.imwrite(str(tmp_path / "board.png"), board)
    (tmp_path / "intrinsics.json").write_text(json.dumps(camera))
    (tmp_path / "frames.csv").write_text(
        "camera_ns,received_ns\n100,130\n300000100,300000120\n"
    )
    for t in [100, 300000100]:
        assert cv2.imwrite(str(tmp_path / f"{t}.jpg"), np.zeros_like(board))
    path: Path = tmp_path / "out.csv"
    measure(tmp_path, tmp_path / "board.png", path, 200)
    assert path.read_text().splitlines()[1:] == [
        "100,130,,,",
        "300000100,300000120,300.0,,",
    ]
    with pytest.raises(FileExistsError):
        measure(tmp_path, tmp_path / "board.png", path, 200)


def test_side_plane_registration_corrects_a_camera_shift() -> None:
    camera, board = calibration()
    original: SideView = SideView.calibrate(camera, board, 200)
    # A shift of 6 px at 500 mm becomes 10 px at the panel, 300 mm away.
    shifted: SideView = SideView.calibrate(camera, np.roll(board, 6, axis=0), 200)
    view: SideView = original.registered(shifted)
    image: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    image[310:330, 120:200] = 200
    assert view.rectify(image)[302, 150, 0] > 180
    assert view.rectify(image)[325, 150, 0] == 0
    wall = view.panel_xyz(370, 210)
    assert wall == pytest.approx((30, 18, 200), abs=1)
    assert view.optical_xyz(wall) == pytest.approx((30, -12, 300), abs=2)
    assert np.linalg.det(view.camera_from_board[:3, :3]) == pytest.approx(1)
    with pytest.raises(ValueError, match="depth"):
        original.registered(SideView.calibrate(camera, board))
    assert view.horizontal_mm(240) == pytest.approx(original.horizontal_mm(240))
    with pytest.raises(ValueError, match="range"):
        original.registered(SideView.calibrate(camera, np.roll(board, 65, axis=1), 200))


def test_tilt_uses_original_grid_origin_and_rejects_wrong_rows() -> None:
    camera, board = calibration()
    reference = SideView.calibrate(camera, board)
    k = np.asarray(camera["k"]).reshape(3, 3)
    rot = cv2.Rodrigues(np.array([0.055, 0.0, 0.0]))[0]
    # Five square rows leave four inner rows. Hide the bottom two.
    top = board.copy()
    top[278:] = 90
    tilted = cv2.warpPerspective(top, k @ rot @ np.linalg.inv(k), (640, 480))
    with pytest.raises(ValueError):
        SideView.calibrate(camera, tilted)
    current = SideView.calibrate(camera, tilted, tilted_from=reference)
    assert current.board_mm == pytest.approx(reference.board_mm, abs=2)
    assert current.camera_from_board[:3, 3] == pytest.approx(
        rot @ reference.camera_from_board[:3, 3], abs=2
    )
    registered = reference.registered_tilt(reference, current)
    assert registered.horizontal_mm(440) == pytest.approx(reference.horizontal_mm(440))
    assert registered.maps[1][318, 440] < 300
    shifted = board.copy()
    shifted[:203] = 90
    with pytest.raises(ValueError, match="Ambiguous row"):
        SideView.calibrate(camera, shifted, tilted_from=reference)


def test_translation_needs_independent_bottom_corners() -> None:
    camera, board = calibration()
    reference = SideView.calibrate(camera, board)
    # Cover only the lower left. A 16 mm translation is too large for
    # the prior pose to uniquely identify the first four detected rows.
    moved = np.roll(board, 16, axis=1)
    moved[278:, :336] = 90
    current = SideView.calibrate(camera, moved, tilted_from=reference)
    assert current.camera_from_board[0, 3] == pytest.approx(16, abs=1)
    moved[278:, :] = 90
    with pytest.raises(ValueError, match="Ambiguous row"):
        SideView.calibrate(camera, moved, tilted_from=reference)


def test_reordered_and_discontinuous_flow() -> None:
    from oasis_perception.motion.flying import BoxcarTracker

    camera, pixels = calibration()
    tracker: BoxcarTracker = BoxcarTracker(SideView.calibrate(camera, pixels), 430)
    assert tracker.sample(100_000_000, pixels)["flow_from_ns"] == 0
    for stamp in (100_000_000, 90_000_000):
        with pytest.raises(ValueError, match="advance"):
            tracker.sample(stamp, pixels)
    assert tracker.sample(166_000_000, pixels)["flow_from_ns"] == 100_000_000
    late = tracker.sample(366_000_000, pixels)
    assert late["flow_from_ns"] == 0 and late["flow_px"] is None


def test_top_border_resolves_absolute_rows_after_translation() -> None:
    camera, board = calibration()
    top = np.roll(board, 36, axis=1)
    top[278:] = 80
    reference = SideView.calibrate(camera, np.roll(board, 36, axis=1))
    current = SideView.calibrate(camera, top, top_border=True)
    assert current.horizontal_mm(440) == pytest.approx(
        reference.horizontal_mm(440), abs=1
    )
    with pytest.raises(ValueError):
        SideView.calibrate(camera, top, top_border=True, tilted_from=reference)
    # Obscure the paper over one white square. With two rows missing
    # from the top this column would instead contain a black square.
    top[140:152, 269:294] = 0
    with pytest.raises(ValueError):
        SideView.calibrate(camera, top, top_border=True)
    with pytest.raises(ValueError):
        SideView.calibrate(camera, 255 - top, top_border=True)


def test_passive_print_audit() -> None:
    from oasis_perception.motion.board_audit import BoardAudit
    from oasis_perception.motion.board_audit import audit_board

    camera, board = calibration()
    result: BoardAudit = audit_board(camera, board)
    assert result.state == "full"
    assert result.transform is not None
    assert result.transform[2, 3] == pytest.approx(500, abs=2)
    assert result.errors.shape == (48,)
    assert result.withheld.shape == (16,)
    assert np.max(result.withheld) < 1
    # Cover the last square row, leaving five corner rows visible
    covered: np.ndarray = board.copy()
    covered[303:] = 160
    partial: BoardAudit = audit_board(camera, covered)
    assert partial.state == "partial"
    assert partial.transform is not None
    assert partial.withheld.shape == (8,)
    np.testing.assert_allclose(partial.transform, result.transform, atol=1)
    # A clear grid without paper above it cannot identify its own phase
    covered[:153] = 0
    assert audit_board(camera, covered).transform is None
    assert audit_board(camera, np.zeros_like(board)).state == "missing"
    with pytest.raises(ValueError):
        audit_board(camera, board[:, :-1])
    with pytest.raises(ValueError):
        audit_board(dict(camera, d=[float("nan")] * 5), board)
