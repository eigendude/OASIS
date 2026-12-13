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
    view: SideView = SideView.calibrate(camera, board, 200)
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
    measure(tmp_path, tmp_path / "board.png", path, 201)
    assert path.read_text().splitlines()[1:] == [
        "100,130,,,",
        "300000100,300000120,300.0,,",
    ]
    with pytest.raises(FileExistsError):
        measure(tmp_path, tmp_path / "board.png", path, 201)
