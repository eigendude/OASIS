# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Physical and occupancy observations must agree on a reviewed print."""

import cv2 as cv
import numpy as np
import pytest

from oasis_control.measurement.station_print import centers
from oasis_control.measurement.support import Row
from oasis_control.train.camera import Camera


def test_board_transfer_is_frozen_and_checks_the_native_grid() -> None:
    k: np.ndarray = np.array([[500.0, 0, 320], [0, 500.0, 160], [0, 0, 1.0]])
    t: np.ndarray = np.diag([1.0, -1.0, -1.0, 1.0])
    t[2, 3] = 500.0
    anchors: list = [
        [320 + (x - 3.5) * 25, 160 + (y - 2.5) * 25] for y in range(3) for x in range(8)
    ]
    spec: Row = dict(
        grid_px=anchors,
        K=k,
        D=[0.0] * 5,
        print_in_T0_mm=np.eye(4),
        camera_from_T0_mm=t,
        size=[640, 480],
    )
    info: Row = dict(k=k.flatten(), d=[0.0] * 5, width=640, height=480)
    grid: np.ndarray = centers(spec, info)
    assert grid.shape == (63, 1, 2)
    np.testing.assert_allclose(grid[0, 0], [220, 85])
    np.testing.assert_allclose(grid[62, 0], [420, 235])
    for change in [
        dict(grid_px=np.array(anchors) + 0.65),
        dict(grid_px=np.array(anchors)[::-1]),
        dict(camera_from_T0_mm=np.eye(4)),
        dict(D=[0.01] * 5),
        dict(print_in_T0_mm=t * 2),
    ]:
        with pytest.raises(ValueError):
            centers(dict(spec, **change), info)
    anchors[1][0] += 2.01
    with pytest.raises(ValueError):
        centers(spec, info)


def test_grid_has_no_motion_or_fallback_authority() -> None:
    camera: Camera = Camera.__new__(Camera)
    camera.registered_print = True
    camera.last_ns = 0
    camera.edge = None
    camera.speed_px_s = 0
    camera.grid = np.asarray(
        [[[x * 40 + 30, y * 40 + 30]] * 9 for y in range(7) for x in range(9)],
        dtype=np.float32,
    )
    im: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    assert camera.observe(im).clear is None
    for y in range(7):
        for x in range(9):
            if (x + y) % 2:
                cv.circle(im, (x * 40 + 30, y * 40 + 30), 10, (150, 150, 150), -1)
    assert camera.observe(im).clear is True
    last: np.ndarray = im.copy()
    last[260:, 340:] = 150
    assert camera.observe(last).clear is False
    im[230:] = 70
    assert camera.observe(im).clear is False
    assert camera.observe(im).rear is None


@pytest.mark.parametrize("initial", [None, -11, -19])
def test_band_relocation_preserves_raw_rays_and_rejects_clipping(
    initial: int | None,
) -> None:
    from oasis_control.measurement.panel import Panel
    from oasis_control.train import contact

    base: Panel = Panel(
        contact.SPEC if initial is None else dict(contact.SPEC, panel_shift_px=initial)
    )
    shift: int = -19 if base.shift != -19 else 0
    spec: Row = dict(contact.SPEC, panel_shift_px=shift)
    moved: Panel = Panel(spec)
    assert moved.shift == shift
    for invalid in [-241, 111, True, 0.2]:
        with pytest.raises(ValueError):
            Panel(dict(spec, panel_shift_px=invalid))
    # Translate a synthetic camera principal point and the search strip
    # together. The two rays must meet the same body in T0.
    k: np.ndarray = np.array(spec["K"])
    # Both the fixed gradient row and the measured band move by the
    # change from the original strip, which can already be displaced.
    delta: int = shift - base.shift
    k[1, 2] += delta
    moved = Panel(dict(spec, K=k))
    assert moved.intersection(510.0, 298.0 + delta) == pytest.approx(
        base.intersection(510.0, 298.0)
    )
