################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""W0 plane interchange and conditional updates in the fixed T0 datum."""

from __future__ import annotations

import cv2 as cv
import numpy as np
from oasis_perception.spatial import skew

from .archive import Record
from .archive import positive
from .archive import strings
from .factors import Estimate
from .factors import propagate
from .factors import root
from .rail import difference


def observation(row: Record) -> Estimate:
    """Decode [inward normal, positive distance] in the named optical frame.

    Boot may be absent on historical tapes. The fit's covariance includes
    every named column. Do not invent independent noise for the remainder.
    """
    if (
        row["schema"] != "oasis.plane/1"
        or row["surface"] != "W0"
        or row["valid"] is not True
        or row["reasons"]
    ):
        raise ValueError("Rejected W0 fit")
    strings(row["sensor"], row["frame"], row["calibration"], row["clock"])
    if not row["evidence"] or not row["generation"]:
        raise ValueError("Missing support identity")
    support: Record = row["support"]
    extent: np.ndarray = np.array(support["extent_m"], float)
    positive(support["count"])
    strings(support["evidence"])
    if (
        extent.shape != (2, 3)
        or not np.isfinite(extent).all()
        or np.any(extent[1] < extent[0])
        or np.count_nonzero(extent[1] > extent[0]) < 2
    ):
        raise ValueError("Invalid spatial support")
    stamps: list[int] = row["support"]["exposures_ns"]
    positive(row["exposure_ns"], *stamps)
    if (
        not stamps
        or max(stamps) != row["exposure_ns"]
        or len(set(stamps)) != len(stamps)
    ):
        raise ValueError("Missing or repeated plane exposures")
    value: Estimate = Estimate(
        np.r_[row["normal"], row["distance_m"]],
        {key: np.asarray(a, float) for key, a in row["factors"].items()},
        frozenset(row["unresolved"]),
    )
    n: np.ndarray = value.mean[:3]
    if value.size != 4 or abs(np.linalg.norm(n) - 1) > 1e-8 or value.mean[3] <= 0:
        raise ValueError("Invalid normal or distance")
    if any(
        np.linalg.norm(n @ a[:3]) > 1e-8 * np.linalg.norm(a)
        for a in value.factors.values()
    ):
        raise ValueError("Radial normal uncertainty")
    if row["covariance"] is not None:
        c: np.ndarray = np.asarray(row["covariance"], float)
        root(c)
        if c.shape != (4, 4) or not np.allclose(
            c, value.cross(value), rtol=1e-7, atol=1e-18
        ):
            raise ValueError("Plane covariance needs explicit source columns")
    else:
        value.unresolved |= {"plane covariance"}
    return value


def predict(camera: Estimate) -> Estimate:
    """T0_from_optical. W0 is y=0, with inward normal +Y."""
    y: np.ndarray = np.array([0.0, 1.0, 0.0])
    r: np.ndarray = camera.mean[:3, :3].T
    j: np.ndarray = np.zeros((4, 6))
    j[:3, 3:] = r @ skew(y)
    j[3, :3] = y
    return propagate(np.r_[r @ y, camera.mean[1, 3]], (camera, j))


def innovation(camera: Estimate, measured: Estimate) -> Estimate:
    """Two tangent components of normal error and signed standoff in m."""
    model: Estimate = predict(camera)
    n: np.ndarray = model.mean[:3]
    if n @ measured.mean[:3] <= 0 or model.mean[3] <= 0:
        raise ValueError("Wrong side of W0")
    basis: np.ndarray = np.linalg.svd(n[None, :])[2][1:]
    j: np.ndarray = np.zeros((3, 4))
    j[:2, :3] = basis
    j[2, 3] = 1
    residual: Estimate = difference(model, measured)
    return propagate(j @ residual.mean, (residual, j))


def condition(target: Estimate, residual: Estimate) -> Estimate:
    """One joint linearized update, for replay. Reuse the SAME innovation
    on every correlated state, once. Do not update the physical datum.
    """
    c: np.ndarray = residual.cross(residual)
    if np.linalg.matrix_rank(c) != residual.size:
        raise ValueError("Unidentified innovation dispersion")
    gain: np.ndarray = -np.linalg.solve(c, residual.cross(target)).T
    if not np.any(gain):
        return target
    delta: np.ndarray = gain @ residual.mean
    if target.mean.ndim == 2:
        mean: np.ndarray = target.mean.copy()
        mean[:3, 3] += delta[:3]
        # Convert the additive correction to fixed-axis errors at the new mean.
        rot, derivative = cv.Rodrigues(delta[3:])
        mean[:3, :3] = rot @ mean[:3, :3]
        j: np.ndarray = np.eye(6)
        j[3:, 3:] = rot
        gain[3:] = (
            np.column_stack(
                [(v.reshape(3, 3) @ rot.T)[[2, 0, 1], [1, 2, 0]] for v in derivative]
            )
            @ gain[3:]
        )
    else:
        mean = target.mean + delta
        j = np.eye(target.size)
    return propagate(mean, (target, j), (residual, gain))


def transfer(target_from_source: Estimate, plane: Estimate) -> Estimate:
    """Change optical frames, retaining uncertain RGB from IR extrinsics."""
    r: np.ndarray = target_from_source.mean[:3, :3]
    t: np.ndarray = target_from_source.mean[:3, 3]
    n: np.ndarray = r @ plane.mean[:3]
    a: np.ndarray = np.zeros((4, 6))
    a[:3, 3:] = -skew(n)
    a[3, :3] = -n
    a[3, 3:] = t @ skew(n)
    b: np.ndarray = np.eye(4)
    b[:3, :3] = r
    b[3, :3] = -t @ r
    return propagate(
        np.r_[n, plane.mean[3] - n @ t], (target_from_source, a), (plane, b)
    )
