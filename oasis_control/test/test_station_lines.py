# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Fixed running-head prediction and evidence boundaries."""

from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.station_identity import PrintKey
from oasis_control.measurement.station_lines import COLUMNS
from oasis_control.measurement.station_lines import TRAIN
from oasis_control.measurement.station_lines import freeze_heads
from oasis_control.measurement.station_lines import joint_apertures
from oasis_control.measurement.station_lines import sleeper_center


def model(cols: tuple[int, ...]) -> np.ndarray:
    return np.array([[345], [420]]) - 0.01 * np.asarray(cols)


KEY: PrintKey = PrintKey("station", "K1", "M1", 1, (0, 0, 640, 480), (1, 1))
STAMPS: tuple[int, ...] = tuple(range(1, 10))


def test_projection() -> None:
    inputs: np.ndarray = np.tile(model(TRAIN), (9, 1, 1))
    inputs[0] += 1
    k: np.ndarray = np.array(
        [[612.0, 0.0, 320.0], [0.0, 612.0, 240.0], [0.0, 0.0, 1.0]]
    )
    q: np.ndarray = np.full_like(inputs, 11.0)
    heads = freeze_heads(
        KEY, "lock", STAMPS, k, np.zeros(5), model(COLUMNS) + 1, inputs, q
    )
    np.testing.assert_allclose(
        heads.predict(KEY, "lock", 10), model(COLUMNS), atol=1e-9, rtol=0
    )
    for key, placement, ns in [
        (replace(KEY, generation=2), "lock", 10),
        (KEY, "lock", 9),
        (KEY, "other", 10),
    ]:
        with pytest.raises(ValueError):
            heads.predict(key, placement, ns)
    for stamps in [STAMPS[::-1], STAMPS[:-1], STAMPS[:-1] + (8,)]:
        with pytest.raises(ValueError):
            freeze_heads(KEY, "lock", stamps, k, np.zeros(5), model(COLUMNS), inputs, q)
    for level in [10.0, np.nan]:
        q[2, 0, 0] = level
        with pytest.raises(ValueError):
            freeze_heads(KEY, "lock", STAMPS, k, np.zeros(5), model(COLUMNS), inputs, q)
    with pytest.raises(ValueError):
        freeze_heads(
            KEY, "lock", STAMPS, k, np.zeros(5), model(COLUMNS), inputs[:, :, :-1], q
        )


def test_staggered_joint() -> None:
    bands: np.ndarray = np.array([[[245.0, 254.0], [390.0, 402.0], [521.0, 532.0]]] * 2)
    mask: np.ndarray = joint_apertures(bands)
    assert mask[:, COLUMNS.index(242)].all()
    assert mask[:, COLUMNS.index(252)].all()
    assert not mask[:, COLUMNS.index(232)].any()
    bands[0, 0, 1] = np.nan
    with pytest.raises(ValueError):
        joint_apertures(bands)


def test_sleeper_center() -> None:
    u: np.ndarray = np.arange(-8, 9, 2) * 0.2
    rows: np.ndarray = np.stack([u + 2.01, u - 2.01, u, u, u])
    rows[2, 6] += 3
    rows[3, 4] = np.nan
    rows[4, :3] = np.nan
    expected: np.ndarray = np.array([2.01, -2.01, 0.0, np.nan, np.nan])
    np.testing.assert_allclose(sleeper_center(rows), expected, atol=1e-12)
    np.testing.assert_allclose(sleeper_center(rows[:, ::-1]), expected, atol=1e-12)
    with pytest.raises(ValueError):
        sleeper_center(rows[:, :-1])
