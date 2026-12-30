################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optical projection, local fit sensitivities and multi-view intersection."""

from __future__ import annotations

import cv2 as cv
import numpy as np
from oasis_perception.spatial import skew

from .factors import Estimate
from .factors import propagate
from .factors import stack


def _project(
    q: np.ndarray, lens: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return pixels, d(pixel)/d(XYZ optical) and d(pixel)/d(lens)."""
    fx, fy, cx, cy = lens[:4]
    if min(fx, fy) <= 0 or q[2] <= 0:
        raise ValueError("Invalid focal length or depth")
    k: np.ndarray = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    z: np.ndarray = np.zeros(3)
    points: np.ndarray = q.reshape(1, 1, 3)
    if lens.size == 8:
        uv, j = cv.fisheye.projectPoints(points, z, z, k, lens[4:])
        return uv.ravel(), j[:, 11:14], j[:, :8]
    if lens.size not in (4, 9):
        raise ValueError("Expected pinhole, equidistant or plumb bob")
    uv, j = cv.projectPoints(points, z, z, k, lens[4:] if lens.size == 9 else None)
    return uv.ravel(), j[:, 3:6], j[:, 6 : 6 + lens.size]


def project(camera: Estimate, point: Estimate, lens: Estimate) -> Estimate:
    """T0 from optical. Lens is fx fy cx cy in px followed by D."""
    local: Estimate = camera.inverse().apply(point)
    uv, a, b = _project(local.mean, lens.mean)
    return propagate(uv, (local, a), (lens, b))


def fit_pose(
    pose: np.ndarray, points: list[Estimate], pixels: list[Estimate], lens: Estimate
) -> Estimate:
    """Linearize an existing full-rank unweighted reprojection least squares fit.

    Fixed membership, Gauss-Newton approximation. The supplied mean must
    be the optimum. Never feed its marginal back as separate evidence.
    """
    camera: Estimate = Estimate(pose)
    rows: list[np.ndarray] = []
    errors: list[Estimate] = []
    for point, pixel in zip(points, pixels, strict=True):
        q: Estimate = camera.inverse().apply(point)
        uv, j, k = _project(q.mean, lens.mean)
        axes: np.ndarray = pose[:3, :3].T
        rows.append(j @ axes @ np.c_[-np.eye(3), skew(point.mean - pose[:3, 3])])
        errors.append(
            propagate(pixel.mean - uv, (pixel, np.eye(2)), (q, -j), (lens, -k))
        )
    design: np.ndarray = np.vstack(rows)
    if np.linalg.matrix_rank(design) < 6:
        raise ValueError("Unobservable camera")
    return propagate(pose, (stack(*errors), np.linalg.pinv(design)))


def ray(camera: Estimate, pixel: Estimate, lens: Estimate) -> tuple[Estimate, Estimate]:
    """Unit T0 sight line. Invert the local distortion branch via Newton."""
    q: np.ndarray = np.r_[(pixel.mean - lens.mean[2:4]) / lens.mean[:2], 1.0]
    # Iteration cap limits work on non-invertible lenses. Verify in px.
    for _ in range(20):
        uv, a, b = _project(q, lens.mean)
        if np.linalg.norm(uv - pixel.mean) < 1e-9:
            break
        q[:2] += np.linalg.solve(a[:, :2], pixel.mean - uv)
    else:
        raise ValueError("No inverse projection")
    r: np.ndarray = camera.mean[:3, :3]
    u: np.ndarray = r @ q / np.linalg.norm(q)
    j: np.ndarray = (
        (np.eye(3) - np.outer(u, u))
        @ r[:, :2]
        @ np.linalg.inv(a[:, :2])
        / np.linalg.norm(q)
    )
    direction: Estimate = propagate(
        u, (camera, np.c_[np.zeros((3, 3)), -skew(u)]), (pixel, j), (lens, -j @ b)
    )
    return propagate(camera.mean[:3, 3], (camera, np.eye(6)[:3])), direction


def triangulate(*rays: tuple[Estimate, Estimate]) -> Estimate:
    """Minimize squared perpendicular distances to two or more unit rays."""
    system: np.ndarray = np.zeros((3, 3))
    rhs: np.ndarray = np.zeros(3)
    blocks: list[np.ndarray] = []
    for centre, direction in rays:
        u: np.ndarray = direction.mean
        if not np.isclose(u @ u, 1, rtol=0, atol=1e-10):
            raise ValueError("Expected unit rays")
        block: np.ndarray = np.eye(3) - np.outer(u, u)
        blocks.append(block)
        system += block
        rhs += block @ centre.mean
    if len(rays) < 2 or np.linalg.matrix_rank(system) < 3:
        raise ValueError("Insufficient parallax")
    x: np.ndarray = np.linalg.solve(system, rhs)
    terms: list[tuple[Estimate, np.ndarray]] = []
    for (centre, direction), block in zip(rays, blocks):
        offset: np.ndarray = x - centre.mean
        depth: float = float(direction.mean @ offset)
        if depth <= 0:
            raise ValueError("Intersection behind camera")
        # Differentiate sum (I - uu') (x - centre) = 0, including residual
        a: np.ndarray = depth * np.eye(3) + np.outer(direction.mean, offset)
        terms.extend(
            [
                (centre, np.linalg.solve(system, block)),
                (direction, np.linalg.solve(system, a)),
            ]
        )
    return propagate(x, *terms)
