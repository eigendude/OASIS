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
from unittest.mock import patch

import cv2
import numpy as np
import pytest
from oasis_perception.cli.experiment_video import PANEL
from oasis_perception.cli.experiment_video import fades
from oasis_perception.cli.experiment_video import frames
from oasis_perception.cli.experiment_video import viewport
from oasis_perception.motion.checkerboard import FAILED
from oasis_perception.motion.checkerboard import LOST
from oasis_perception.motion.checkerboard import NS
from oasis_perception.motion.checkerboard import Detection
from oasis_perception.motion.checkerboard import Rectifier
from oasis_perception.motion.checkerboard import decode
from oasis_perception.motion.checkerboard import read_results
from oasis_perception.motion.checkerboard import review_states
from oasis_perception.motion.checkerboard import transitions


CAMERA: dict[str, Any] = {
    "frame": "camera",
    "width": 640,
    "height": 480,
    "model": "plumb_bob",
    "k": [500, 0, 320, 0, 500, 240, 0, 0, 1],
    "d": [0.06, 0, 0.002, -0.003, 0],
    "r": cv2.Rodrigues(np.array([0.0, 0.03, 0.0]))[0].flatten().tolist(),
    "p": [510, 0, 318, 0, 0, 505, 241, 0, 0, 0, 1, 0],
}
GRID: np.ndarray = np.array(
    [(200.25 + 30 * x, 110.75 + 30 * y) for y in range(6) for x in range(8)], np.float32
)


def sample(ns: int, found: bool = True) -> dict[str, Any]:
    return {
        "header": {
            "frame_id": "camera",
            "stamp": {"sec": ns // NS, "nanosec": ns % NS},
        },
        "image_width": 640,
        "image_height": 480,
        "pattern_width": 8,
        "pattern_height": 6,
        "valid": True,
        "found": found,
        "corners_xy": GRID.flatten().tolist() if found else [],
    }


def test_exact_stamp_and_order(tmp_path: Path) -> None:
    t: int = 1_797_155_000 * NS + 1234
    wrong: dict[str, Any] = sample(t + 1)
    wrong["header"]["frame_id"] = "other"
    path: Path = tmp_path / "checkerboard.jsonl"
    assert not read_results(path, CAMERA)
    rows: list[dict[str, Any]] = [
        sample(t + 2, False),
        wrong,
        sample(t),
        sample(t + 3),
        sample(t + 3),
    ]
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    results: dict[int, Detection] = read_results(path, CAMERA)
    np.testing.assert_array_equal(results[t].points, GRID)
    assert t + 1 not in results
    assert results[t + 2] is LOST
    assert results[t + 3] is FAILED


def test_invalid_results() -> None:
    for change in (
        {"valid": False},
        {"found": False},
        {"image_width": 639},
        {"corners_xy": [1, 2]},
        {"pattern_width": 6},
        {"corners_xy": [float("nan")] * 96},
    ):
        assert decode({**sample(NS), **change}, CAMERA) is FAILED


def test_transform_matches_pixel_map() -> None:
    rect: Rectifier = Rectifier(CAMERA)
    # Look up distorted source locations for two rectified pixel centers
    raw: np.ndarray = np.array(
        [[m[y, x] for m in rect.maps] for x, y in ((123, 190), (412, 313))]
    )
    actual: np.ndarray = rect.project(raw, (23, 40, 500, 320), (1000, 240))
    np.testing.assert_allclose(actual, [[200.5, 112.375], [778.5, 204.625]], atol=0.001)


def test_visibility_windows() -> None:
    stamps: list[int] = [i * 100_000_000 for i in range(12)]
    states: list[str] = ["visible"] * 4 + ["hidden"] * 4 + ["visible"] * 4
    assert transitions(stamps, states, 0.2) == {
        stamps[2]: "corners",
        stamps[3]: "corners",
        stamps[4]: "lost",
        stamps[5]: "lost",
        stamps[8]: "corners",
        stamps[9]: "corners",
    }
    assert not transitions(stamps, states, 0)
    states[3] = "missing"
    states[7] = "error"
    assert not transitions(stamps, states, 0.5)
    assert not transitions([NS, 2 * NS], ["visible", "hidden"], 0.5)
    with pytest.raises(ValueError):
        transitions(stamps, states, -1)


def test_unstable_reversal_is_one_loss() -> None:
    stamps: list[int] = [i * 100_000_000 for i in range(12)]
    # At the edge of the print the detector reported one brief recovery
    raw: list[str] = ["visible"] * 5 + ["hidden", "visible"] + ["hidden"] * 5
    states: list[str] = review_states(stamps, raw)
    assert states[5:7] == ["unstable", "unstable"]
    events: dict[int, str] = transitions(stamps, states, 0.3)
    assert events == {
        stamps[i]: "corners" if i < 5 else "lost" for i in (2, 3, 4, 7, 8, 9)
    }
    for key in ("missing", "error"):
        raw[5] = key
        assert not transitions(stamps, review_states(stamps, raw), 0.3)


def test_short_glimpses_do_not_trigger_artwork() -> None:
    stamps: list[int] = [i * 100_000_000 for i in range(8)]
    for a, b in (("visible", "hidden"), ("hidden", "visible")):
        states: list[str] = review_states(stamps, [a] * 3 + [b] * 2 + [a] * 3)
        assert not transitions(stamps, states, 0.5)
    # One sample before a gap cannot confirm a two-exposure run after it
    assert review_states([0, NS, NS + 1], ["visible"] * 3) == ["unstable"] * 3


def test_fades_never_cross_between_artwork() -> None:
    levels: list[float] = fades([""] + ["corners"] * 7 + ["lost"] * 7 + [""])
    assert levels[0] == levels[-1] == 0
    assert levels[1:8] == levels[8:15] == [0.25, 0.5, 0.75, 1, 0.75, 0.5, 0.25]


def test_recorded_render_never_redetects(tmp_path: Path) -> None:
    stamps: list[int] = [NS + round(i * NS / 15) for i in range(11)]
    (tmp_path / "intrinsics.json").write_text(json.dumps(CAMERA))
    for t in stamps:
        assert cv2.imwrite(
            str(tmp_path / f"{t}.jpg"), np.zeros((480, 640, 3), np.uint8)
        )
    rows: list[dict[str, str]] = [{"camera_ns": str(t)} for t in stamps]
    chapter: dict[str, str] = {
        "source": "test",
        "title": "Review",
        "crop": "44 10 560 420",
        "local_zero_ns": str(NS),
    }
    observations: list[dict[str, Any]] = [
        sample(t, not 3 <= i < 6) for i, t in enumerate(stamps[:9])
    ]
    observations.append({**sample(stamps[9]), "valid": False})
    (tmp_path / "checkerboard.jsonl").write_text(
        "\n".join(json.dumps(r) for r in observations)
    )
    with patch("cv2.findChessboardCornersSB", side_effect=AssertionError), patch(
        "cv2.drawChessboardCorners"
    ) as draw:
        assert len(list(frames(tmp_path, rows, chapter, 11, 0.5, False))) == 11
        assert draw.call_count == 6
        expected: np.ndarray = Rectifier(CAMERA).project(
            GRID, (44, 10, 560, 420), PANEL
        )
        np.testing.assert_allclose(draw.call_args.args[2].reshape(-1, 2), expected)
        with pytest.raises(ValueError):
            list(frames(tmp_path, rows, chapter, 11, 0.5, True))


def test_crop_bounds() -> None:
    assert viewport({}) == (0, 0, 640, 480)
    with pytest.raises(ValueError):
        viewport({"crop": "10 20 640 480"})


def test_held_frame_keeps_exposure_readings(tmp_path: Path) -> None:
    (tmp_path / "intrinsics.json").write_text(json.dumps(CAMERA))
    assert cv2.imwrite(str(tmp_path / f"{NS}.jpg"), np.zeros((480, 640, 3), np.uint8))
    rows: list[dict[str, str]] = [
        {
            "camera_ns": str(NS),
            "relative_s": "0.00",
            "edge_px": "111",
            "station_mA": "117",
            "requested_v": "2.5",
            "shift_right_mm": "-30",
        }
    ]
    chapter: dict[str, str] = {
        "source": "test",
        "title": "Held",
        "local_zero_ns": str(NS),
        "compare_edges": "yes",
    }
    with patch("cv2.findChessboardCornersSB", side_effect=AssertionError), patch(
        "cv2.drawChessboardCorners", side_effect=AssertionError
    ):
        images: list[np.ndarray] = [
            np.asarray(img) for img in frames(tmp_path, rows, chapter, 4, 0.5, False)
        ]
    # Readings, coverage and the image stay fixed while the clock marks a hold
    np.testing.assert_array_equal(images[0][150:660], images[3][150:660])
    assert not np.array_equal(images[0][100:145], images[3][100:145])
