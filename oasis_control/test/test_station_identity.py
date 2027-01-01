# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Check absolute rank with a print whose interior repeats every two cells."""

from dataclasses import replace

import cv2 as cv
import numpy as np
import pytest

from oasis_control.measurement.station_identity import PrintKey
from oasis_control.measurement.station_identity import confirm
from oasis_control.measurement.station_identity import identify


def print_frame() -> np.ndarray:
    im: np.ndarray = np.full((480, 640), 187, np.uint8)
    for y in range(7):
        for x in range(9):
            if (x + y) % 2 == 0:
                im[34 + 32 * y : 66 + 32 * y, 130 + 32 * x : 162 + 32 * x] = 25
    return cv.GaussianBlur(im, (5, 5), 0.8)


KEY: PrintKey = PrintKey("station", "K", "A", 43, (0, 0, 640, 480), (1, 1))


def test_partial_requires_known_origin_and_current_exposure() -> None:
    f: np.ndarray = print_frame()
    idx = identify(f, KEY, 22)
    a: np.ndarray = np.asarray(idx.points[:24])
    f[154:] = 156
    with pytest.raises(ValueError):
        identify(f, KEY, 25)
    assert confirm(idx, f, KEY, 25, a).shape == (24, 2)
    for du, dv in [(1, 0), (0, 1), (2, 0), (0, 2), (-1, 1)]:
        with pytest.raises(ValueError):
            confirm(idx, f, KEY, 25, a + np.array([du, dv]) * 32)
    for points in [
        a[::-1],
        a.reshape(3, 8, 2)[:, ::-1].reshape(-1, 2),
        a + np.nan,
        a[:-1],
    ]:
        with pytest.raises(ValueError):
            confirm(idx, f, KEY, 25, points)
    for key in [
        replace(KEY, generation=44),
        replace(KEY, binning=(2, 2)),
        replace(KEY, lens="K2"),
        replace(KEY, mapping="B"),
        replace(KEY, crop=(1, 0, 640, 480)),
    ]:
        with pytest.raises(ValueError):
            confirm(idx, f, key, 25, a)
    for stamp in [21, 22]:
        with pytest.raises(ValueError):
            confirm(idx, f, KEY, stamp, a)
    f[0:35] = 25
    with pytest.raises(ValueError):
        confirm(idx, f, KEY, 25, a)


def test_no_carried_grid() -> None:
    f: np.ndarray = print_frame()
    idx = identify(f, KEY, 22)
    for frame in [
        np.roll(f, 64, axis=1),
        np.roll(f, 32, axis=0),
        255 - f,
        np.zeros_like(f),
        np.roll(f, 3, axis=1),
    ]:
        with pytest.raises(ValueError):
            confirm(idx, frame, KEY, 23, np.array(idx.points[:24]))
