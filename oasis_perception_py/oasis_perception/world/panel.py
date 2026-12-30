################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline uncertainty adapter for the two-ray Station contact measurement."""

from __future__ import annotations

import cv2 as cv
import numpy as np

from .archive import Record
from .archive import digest
from .factors import Estimate
from .factors import propagate
from .factors import root
from .factors import stack
from .optics import ray


def calibration(spec: Record, survey: str) -> tuple[Estimate, Estimate, Estimate]:
    """T0 from optical, intrinsics and edge-to-wheel offset in metres.

    The conditional calibration ensemble uses absolute Rodrigues vector,
    optical translation and offset in one joint distribution. Convert
    its rotation derivative to the fixed-axis convention before inversion.
    """
    if (
        spec["schema"] != "oasis.station.contact/1"
        or survey != spec["survey"]
        or spec.get("commissioned", True) is not True
        or np.asarray(spec.get("parameter_covariance")).shape != (7, 7)
        or spec.get("parameter_order")
        != ["rx_rad", "ry_rad", "rz_rad", "tx_m", "ty_m", "tz_m", "offset_m"]
    ):
        raise ValueError("Wrong Station registration")
    matrix: np.ndarray = np.array(spec["camera_from_T0_mm"], float)
    matrix[:3, 3] /= 1000
    rotation: np.ndarray = matrix[:3, :3]
    r: np.ndarray = cv.Rodrigues(rotation)[0]
    # For each parameter, dR R' is the skew of its fixed-axis derivative
    derivative: np.ndarray = cv.Rodrigues(r)[1].reshape(3, 3, 3) @ rotation.T
    axes: np.ndarray = derivative[:, [2, 0, 1], [1, 2, 0]].T
    basis: np.ndarray = root(np.asarray(spec["parameter_covariance"]))
    key: str = "station/contact/" + digest(spec)
    unknown: frozenset[str] = frozenset(spec["shared_unresolved"])
    camera: Estimate = Estimate(
        matrix, {key: np.vstack((basis[3:6], axes @ basis[:3]))}, unknown
    )
    offset: Estimate = Estimate(
        np.array([spec["edge_to_contact_mm"] * 0.001]), {key: basis[6:]}, unknown
    )
    k: np.ndarray = np.array(spec["K"])
    lens: Estimate = Estimate(
        np.r_[k[0, 0], k[1, 1], k[:2, 2], spec["D"]],
        unresolved=frozenset(["intrinsics and distortion"]),
    )
    return camera.inverse(), lens, offset


def intersect(line: tuple[Estimate, Estimate], axis: int, plane: Estimate) -> Estimate:
    """T0 intersection with one coordinate plane, including its motion."""
    centre, u = line
    if not u.mean[axis]:
        raise ValueError("Parallel ray")
    depth: float = float((plane.mean[0] - centre.mean[axis]) / u.mean[axis])
    if depth <= 0:
        raise ValueError("Behind camera")
    j: np.ndarray = u.mean[:, None] / u.mean[axis]
    block: np.ndarray = np.eye(3) - j @ np.eye(3)[[axis]]
    return propagate(
        centre.mean + depth * u.mean, (centre, block), (u, depth * block), (plane, j)
    )


def measure(
    camera: Estimate,
    lens: Estimate,
    offset: Estimate,
    pixel: Estimate,
    height: Estimate,
    board: Estimate,
) -> Estimate:
    """Return [T0 contact s, local stripe x, edge X, side Y] in metres.

    Match measurement/panel.py and native/panel.cpp. The first ray uses
    the stripe sample 46 px before the end. The second uses the end at
    the centre of the detector band. They share u and the entire lens.
    """
    stripe: Estimate = propagate(pixel.mean - [46.0, 0.0], (pixel, np.eye(2)))
    end: Estimate = propagate(
        np.array([pixel.mean[0], 291.5]), (pixel, np.diag([1.0, 0.0]))
    )
    side: Estimate = intersect(ray(camera, stripe, lens), 2, height).select([1])
    edge: Estimate = intersect(ray(camera, end, lens), 1, side).select([0])
    one: np.ndarray = np.ones((1, 1))
    s: Estimate = propagate(edge.mean + offset.mean, (edge, one), (offset, one))
    local: Estimate = board.inverse().apply(stack(edge, side, height)).select([0])
    return stack(s, local, edge, side)
