################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Measured departures and counterfactual loss of travel at Motor 01."""

from __future__ import annotations

import numpy as np
import pytest


def test_handle_and_true_end() -> None:
    pytest.importorskip("cv2")
    from oasis_control.train.camera import panel_end

    image: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    image[275:383, :445, 2] = 25
    image[275:383, 445:, 0] = 20
    image[303:312, 395:407, 2] = 65
    assert abs(panel_end(image, 407) - 443) <= 1
    assert panel_end(image, 443) == 443
    assert panel_end(image, 250) == 250
    assert panel_end(image * 0, 407) == 407


def test_right_entry() -> None:
    pytest.importorskip("cv2")
    from oasis_control.train.camera import right_continues

    # Upper face around the false +101.7 mm rear, then true +104.2 mm
    image: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    image[281:318, :, 2] = 42
    image[281:318, 587:, 2] = 48
    assert right_continues(image, 573)
    image[281:318, 594:, 2] = 11
    assert not right_continues(image, 580)
    assert not right_continues(image * 0, 580)
    assert not right_continues(image, 565)


def test_partial_exit_requires_unique_matching_patch() -> None:
    pytest.importorskip("cv2")
    from oasis_control.train.camera import ExitPatch

    red: np.ndarray = np.zeros((480, 640), np.uint8)
    red[310:360, 100:121] = 90
    red[326:353, 104:109] = 0
    patch: ExitPatch = ExitPatch()
    assert patch.observe(red, 58) == 89
    assert patch.observe(np.roll(red, -40, axis=1), None) == 49
    assert patch.observe(np.roll(red, -80, axis=1), None) == 9
    assert patch.observe(red, None) is None
    for bad in (red * 0, np.maximum(red, np.roll(red, -45, axis=1))):
        patch.observe(red, 58)
        assert patch.observe(bad, None) is None
        assert patch.observe(red, None) is None


def test_panel_search_uses_exposure_spacing(monkeypatch: pytest.MonkeyPatch) -> None:
    pytest.importorskip("cv2")
    from oasis_control.train import camera

    strip: np.ndarray = np.zeros((480, 640, 3), np.uint8)

    def measured(
        image: np.ndarray, previous: int, *, verify_end: bool = False, radius: int = 50
    ) -> int | None:
        return 170 if abs(previous - 170) <= radius else None

    monkeypatch.setattr(camera, "locate", measured)
    follow = camera.follow_exit
    assert follow(strip, 251, 0.13331, 555) == 170
    for gap, speed_px_s in (
        (0.067, 555),
        (0.2, 555),
        (0.13331, 0),
        (0.13331, -555),
        (0.13331, 240),
    ):
        assert follow(strip, 251, gap, speed_px_s) is None


def test_elapsed_time_search_rejects_competing_panels(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pytest.importorskip("cv2")
    from oasis_control.train import camera

    strip: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    candidates = [190]

    def measured(
        image: np.ndarray, previous: int, *, verify_end: bool = False, radius: int = 50
    ) -> int | None:
        return next((x for x in candidates if abs(previous - x) <= radius), None)

    monkeypatch.setattr(camera, "locate", measured)
    assert camera.follow_exit(strip, 251, 0.108, 570) == 190
    candidates.append(203)
    assert camera.follow_exit(strip, 251, 0.108, 570) is None
    candidates[:] = [142]
    assert camera.follow_exit(strip, 251, 0.19, 570) == 142
    for gap in (0.201, 0.25, -0.19):
        assert camera.follow_exit(strip, 251, gap, 570) is None
    candidates[:] = [258]
    assert camera.follow_exit(strip, 251, 0.13, 570) is None


def test_stationary_gap_requires_new_unique_direct_edge() -> None:
    pytest.importorskip("cv2")
    from oasis_perception.motion.edge import EDGE_ROW

    from oasis_control.train.camera import follow_exit

    strip: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    x: int = 285
    strip[275:383, :x, 1:] = 120
    strip[EDGE_ROW + 12 : EDGE_ROW + 25, :x] = 0
    patch: np.ndarray = strip[275:383, x - 30 : x + 24].copy()
    assert follow_exit(strip, x, 0.133, 0, patch) == x
    assert follow_exit(strip, x, 0.201, 0, patch) is None
    assert follow_exit(strip, x, 0.133, 0) is None
    assert follow_exit(strip, x, 0.133, 0, 255 - patch) is None
    for shift in (-18, -1, 1, 18):
        assert follow_exit(np.roll(strip, shift, axis=1), x, 0.133, 0, patch) is None
    assert follow_exit(strip * 0, x, 0.133, 0, patch) is None


def test_static_competing_patch(monkeypatch: pytest.MonkeyPatch) -> None:
    pytest.importorskip("cv2")
    from oasis_control.train import camera

    def measured(
        image: np.ndarray, previous: int, *, verify_end: bool = False, radius: int = 50
    ) -> int | None:
        return next((x for x in [282, 292] if abs(previous - x) <= radius), None)

    monkeypatch.setattr(camera, "locate", measured)
    strip: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    strip[275:310, :, 1] = 145
    patch: np.ndarray = strip[275:383, 252:306].copy()
    assert camera.follow_exit(strip, 282, 0.133, 0, patch) is None
