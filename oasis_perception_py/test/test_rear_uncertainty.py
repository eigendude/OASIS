################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent perturbed physical geometry for the stripe Jacobian."""

from __future__ import annotations

import cv2
import numpy as np
import pytest
from oasis_perception.train.rear_uncertainty import PARAMETERS
from oasis_perception.train.rear_uncertainty import bracket
from oasis_perception.train.rear_uncertainty import effects
from oasis_perception.train.rear_uncertainty import linearize
from oasis_perception.train.rear_uncertainty import wheel_reference


def rotation(vector: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(vector)[0]


def fixture() -> dict:
    # Synthetic oblique view, including decentring and radial distortion
    camera: np.ndarray = np.eye(4)
    camera[:3, :3] = rotation(np.array([-2.18, 0.15, 0.04]))
    camera[:3, 3] = [330.0, 520.0, 310.0]
    axis: np.ndarray = np.eye(4)
    axis[:3, :3] = rotation(np.array([0.07, -0.11, 3.08]))
    axis[:3, 3] = [200.0, 27.0, 124.0]
    return {
        "camera_from_T0_mm": np.linalg.inv(camera),
        "legacy_axis": axis,
        "K": [[445.0, 0, 313], [0, 451, 215], [0, 0, 1]],
        "D": [-0.017, 0.005, -0.003, -0.002, 0.031],
        "panel_shift_px": -11,
    }


def reference(data: dict, u: float, v: float, p: np.ndarray) -> np.ndarray:
    """Independent nonlinear model. Perturb the whole pose before casting."""
    q: dict = dict(zip(PARAMETERS, p, strict=True))
    k: np.ndarray = np.array(data["K"], float)
    k[0, 0] += q["fx"]
    k[1, 1] += q["fy"]
    k[:2, 2] += p[9:11]
    d: np.ndarray = np.array(data["D"]) + p[11:16]
    camera: np.ndarray = np.linalg.inv(data["camera_from_T0_mm"])
    base: np.ndarray = np.array([0.0, 168.0, 19.2])
    track: np.ndarray = rotation(p[25:28]).T
    origin: np.ndarray = base + track @ (camera[:3, 3] + p[16:19] - base - p[22:25])
    pair: np.ndarray = np.array(
        [[u + p[0] - 46 + p[2], v + p[1]], [u + p[0], 291.5 + data["panel_shift_px"]]]
    )
    rays: np.ndarray = cv2.undistortPoints(pair[:, None, :], k, d).reshape(2, 2)
    a, b = (track @ rotation(p[19:22]) @ camera[:3, :3] @ np.c_[rays, [1, 1]].T).T
    top: np.ndarray = origin + a * (107.2 + p[3] - origin[2]) / a[2]
    normal: np.ndarray = np.array([-p[5], 1.0, -p[6]])
    contact: np.ndarray = origin + b * ((top - origin) @ normal + p[4]) / (b @ normal)
    point: np.ndarray = np.array([contact[0], contact[1], top[2]])
    axis: np.ndarray = data["legacy_axis"]
    return np.array(
        [
            *point[:2],
            (point - axis[:3, 3] - p[28:31]) @ rotation(p[31:34]) @ axis[:3, 0],
        ]
    )


@pytest.mark.parametrize("u", [310.0, 442.0, 510.0])
def test_all_parameters(u: float) -> None:
    data: dict = fixture()
    v: float = 296.0
    y, j = linearize(data, u, v)
    np.testing.assert_allclose(
        y, reference(data, u, v, np.zeros(len(PARAMETERS))), atol=1e-10, rtol=0
    )
    h: float = 1e-5
    numeric: np.ndarray = np.array(
        [
            (reference(data, u, v, p) - reference(data, u, v, -p)) / (2 * h)
            for p in h * np.eye(len(PARAMETERS))
        ]
    ).T
    np.testing.assert_allclose(j, numeric, atol=2e-7, rtol=2e-7)
    np.testing.assert_allclose(j[:, 16:19] + j[:, 22:25], 0, atol=1e-12)


def test_shared_effects() -> None:
    _, j = linearize(fixture(), 420.0, 290.0)
    same: np.ndarray = np.eye(len(PARAMETERS))[:, [0, 22]]
    np.testing.assert_array_equal(effects((j, same), (-j, same)), np.zeros((3, 2)))
    with pytest.raises(ValueError):
        effects((j, same), (-j, same[:, :1]))
    with pytest.raises(ValueError):
        effects((j, same * np.nan))


def test_crossing() -> None:
    x: np.ndarray = np.array([53.0, 21.0, 40.0, 0.0, 0.064])
    stamp, j = bracket(*x)
    assert stamp == pytest.approx(0.026)
    assert j[0] + j[1] == pytest.approx(0.002)
    assert sum(j[:3]) == pytest.approx(0)
    assert sum(j[3:]) == pytest.approx(1)
    h: float = 1e-6
    np.testing.assert_allclose(
        j,
        [
            (bracket(*(x + p))[0] - bracket(*(x - p))[0]) / (2 * h)
            for p in np.eye(5) * h
        ],
        atol=1e-9,
    )
    with pytest.raises(ValueError):
        bracket(38.0, 42.0, 40.0, 0.0, 0.05)
    with pytest.raises(ValueError):
        bracket(43.0, 34.0, 40.0, 0.05, 0.05)


def test_invalid_inputs() -> None:
    data: dict = fixture()
    for val in [-1, np.nan, 640]:
        with pytest.raises(ValueError):
            linearize(data, val, 300.0)
    for key, value in [
        ("K", np.eye(2)),
        ("D", [0.0] * 8),
        ("legacy_axis", np.zeros((4, 4))),
        ("camera_from_T0_mm", np.diag([-1.0, 1, 1, 1])),
    ]:
        with pytest.raises(ValueError):
            linearize({**data, key: value}, 440.0, 290.0)


def test_reference_offset_and_shared_axis() -> None:

    spec: dict = fixture()
    val, j = wheel_reference(spec, 144.0, 0.6, 187.0, 107.2)
    axis: np.ndarray = spec["legacy_axis"]
    p: np.ndarray = np.array([144.0, 0.6, 187.0, 107.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def project(t: np.ndarray) -> float:
        point: np.ndarray = np.array([t[0] - t[1], t[2], t[3]])
        return float((point - axis[:3, 3] - t[4:7]) @ rotation(t[7:]) @ axis[:3, 0])

    assert val == pytest.approx(project(p))
    h: float = 1e-5
    np.testing.assert_allclose(
        j,
        [(project(p + e) - project(p - e)) / (2 * h) for e in h * np.eye(10)],
        atol=1e-7,
    )
    _, deriv = linearize(spec, 442.0, 290.0)
    np.testing.assert_allclose(j[4:7], deriv[2, 28:31])
    with pytest.raises(ValueError):
        wheel_reference(spec, np.nan, 0.6, 187.0, 107.2)
