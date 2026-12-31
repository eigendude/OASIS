################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Signed Station rear sensitivities. NumPy only, no registration or policy.

Coordinates in mm, rotations in radians, raw grid in px. Camera perturbations
translate its centre and left-rotate camera-to-track axes in track coordinates.
Track perturbations move the railway about J0 under a fixed camera. Supply a
fitted perturbation in ONE representation, or its actual joint influences.
Axis perturbations translate the reporting origin and rotate its direction
in the same coordinate frame. D follows OpenCV k1,k2,p1,p2,k3 order.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import numpy as np


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


PARAMETERS: tuple[str, ...] = (
    "u",
    "v",
    "inboard_u",
    "height",
    "side_step",
    "dy_dx",
    "dy_dz",
    "fx",
    "fy",
    "cx",
    "cy",
    "k1",
    "k2",
    "p1",
    "p2",
    "k3",
    "cam_x",
    "cam_y",
    "cam_z",
    "cam_rx",
    "cam_ry",
    "cam_rz",
    "rail_x",
    "rail_y",
    "rail_z",
    "rail_rx",
    "rail_ry",
    "rail_rz",
    "axis_x",
    "axis_y",
    "axis_z",
    "axis_rx",
    "axis_ry",
    "axis_rz",
)
_I: np.ndarray = np.eye(len(PARAMETERS))


def _pose(raw: object) -> np.ndarray:
    m: np.ndarray = np.asarray(raw, dtype=float)
    if (
        m.shape != (4, 4)
        or not np.isfinite(m).all()
        or not np.array_equal(m[3], [0, 0, 0, 1])
        or np.linalg.det(m[:3, :3]) <= 0
        or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), rtol=0, atol=1e-7)
    ):
        raise ValueError("Expected a rigid 4x4 transform")
    return m


def _unproject(
    pixel: np.ndarray, dp: np.ndarray, k: np.ndarray, d: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Differentiate the same five inverse Brown iterations as Panel.ray."""
    f: np.ndarray = k.diagonal()[:2]
    target: np.ndarray = (pixel - k[:2, 2]) / f
    dt: np.ndarray = (dp - _I[9:11] - target[:, None] * _I[7:9]) / f[:, None]
    k1, k2, p1, p2, k3 = d
    dk1, dk2, dp1, dp2, dk3 = _I[11:16]
    x, y = target
    dx, dy = dt
    for _ in range(5):
        s: float = x * x + y * y
        ds: np.ndarray = 2 * (x * dx + y * dy)
        radial: float = 1 + s * (k1 + s * (k2 + s * k3))
        if not radial > 0:
            raise ValueError("Invalid radial correction")
        dr: np.ndarray = (
            s * (dk1 + s * (dk2 + s * dk3)) + (k1 + 2 * s * k2 + 3 * s * s * k3) * ds
        )
        a: float = 2 * x * y
        da: np.ndarray = 2 * (x * dy + y * dx)
        b: float = s + 2 * x * x
        c: float = s + 2 * y * y
        db: np.ndarray = ds + 4 * x * dx
        dc: np.ndarray = ds + 4 * y * dy
        x, y = (target - np.array([a * p1 + b * p2, c * p1 + a * p2])) / radial
        dx = (dt[0] - a * dp1 - b * dp2 - p1 * da - p2 * db - x * dr) / radial
        dy = (dt[1] - c * dp1 - a * dp2 - p1 * dc - p2 * da - y * dr) / radial
    return np.array([x, y, 1.0]), np.vstack((dx, dy, np.zeros_like(dx)))


def linearize(
    spec: Mapping[str, Any],
    u: float,
    v: float,
    *,
    pivot: tuple[float, float, float] = (0.0, 168.0, 19.2),
) -> tuple[np.ndarray, np.ndarray]:
    """Return [edge, side, rear] in mm and its 3 × len(PARAMETERS) Jacobian.

    Use the already composed candidate transform, with no second lock shift.
    Height changes both the band intersection and reported Z. Side_step is
    the extra lateral displacement at the end. dy_dx and dy_dz are side
    slopes about the inboard band point. inboard_u perturbs that sample
    alone. All derivatives condition on unchanged feature membership.
    """
    k: np.ndarray = np.asarray(spec["K"], float)
    d: np.ndarray = np.asarray(spec["D"], float)
    shift: float = spec["panel_shift_px"]
    if (
        k.shape != (3, 3)
        or d.shape != (5,)
        or not np.isfinite(k).all()
        or not np.isfinite(d).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or k[0, 1] != 0
        or k[1, 0] != 0
        or not np.array_equal(k[2], [0, 0, 1])
        or not (46 <= u < 640 and 0 <= v < 480)
        or not -240 <= shift <= 110
    ):
        raise ValueError("Expected native Station grid and five lens terms")
    camera: np.ndarray = np.linalg.inv(_pose(spec["camera_from_T0_mm"]))
    axis: np.ndarray = _pose(spec["legacy_axis"])
    o: np.ndarray = camera[:3, 3]
    # Inverse track rotation about the specified physical pivot
    do: np.ndarray = _I[16:19] - _I[22:25] + _skew(o - np.asarray(pivot)) @ _I[25:28]

    def ray(pixel: np.ndarray, dp: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        q, dq = _unproject(pixel, dp, k, d)
        r: np.ndarray = camera[:3, :3] @ q
        return r, camera[:3, :3] @ dq + _skew(r) @ (_I[25:28] - _I[19:22])

    # Panel samples the upper band 46 px inboard, then the edge at the
    # centre of rows 286..297 after moving the colour strip
    a, da = ray(np.array([u - 46, v]), np.stack((_I[0] + _I[2], _I[1])))
    b, db = ray(np.array([u, 291.5 + shift]), np.stack((_I[0], np.zeros_like(_I[0]))))
    if abs(a[2]) < 1e-10 or abs(b[1]) < 1e-10:
        raise ValueError("Grazing ray")
    # Station running height 19.2 plus the 88 mm band height
    z: float = 107.2
    h: float = (z - o[2]) / a[2]
    top: np.ndarray = o + h * a
    dt: np.ndarray = do + h * da + np.outer(a, (_I[3] - do[2] - h * da[2]) / a[2])
    length: float = (top[1] - o[1]) / b[1]
    if min(h, length) <= 0:
        raise ValueError("Intersection behind camera")
    end: np.ndarray = o + length * b
    side: np.ndarray = dt[1] + _I[4] + (end[0] - top[0]) * _I[5] + (end[2] - z) * _I[6]
    edge: np.ndarray = (
        do[0] + length * db[0] + b[0] * (side - do[1] - length * db[1]) / b[1]
    )
    rel: np.ndarray = np.array([end[0], top[1], z]) - axis[:3, 3]
    direction: np.ndarray = axis[:3, 0]
    rear: np.ndarray = (
        direction @ (np.stack((edge, side, _I[3])) - _I[28:31])
        + np.cross(direction, rel) @ _I[31:34]
    )
    result: np.ndarray = np.array([end[0], top[1], direction @ rel])
    j: np.ndarray = np.stack((edge, side, rear))
    if not np.isfinite(j).all() or not np.isfinite(result).all():
        raise ValueError("Nonfinite projection")
    return result, j


def effects(*terms: tuple[np.ndarray, np.ndarray]) -> np.ndarray:
    """Sum signed J @ F before forming a covariance or taking extrema.

    All terms must use identical ordered latent columns. Insert zeros only
    for known absent influences. Distinct sources need distinct columns.
    This does not infer independence or fill missing uncertainty.
    """
    if not terms or any(j.ndim != 2 or f.ndim != 2 for j, f in terms):
        raise ValueError("No supplied effects")
    total: np.ndarray = np.zeros((terms[0][0].shape[0], terms[0][1].shape[1]))
    for j, f in terms:
        if (j.shape[0], f.shape[1]) != total.shape:
            raise ValueError("Mismatched factor basis")
        total += j @ f
    if not np.isfinite(total).all():
        raise ValueError("Nonfinite signed effects")
    return total


def bracket(
    first: float, last: float, plane: float, start: float, stop: float
) -> tuple[float, np.ndarray]:
    """Forward secant timestamp and gradient in argument order.

    Use seconds relative to one local epoch. Inputs must separately meet
    the consumer's direction, support, age, spacing and continuity checks.
    """
    if not (
        np.isfinite([first, last, plane, start, stop]).all()
        and first > plane > last
        and stop > start
    ):
        raise ValueError("Invalid forward bracket")
    w: float = (first - plane) / (first - last)
    inv: float = (stop - start) / (first - last)
    return start + w * (stop - start), np.array(
        [(1 - w) * inv, w * inv, -inv, 1 - w, w]
    )


def wheel_reference(
    spec: Mapping[str, Any], wheel: float, offset: float, side: float, height: float
) -> tuple[float, np.ndarray]:
    """Return signed reference mm and derivative with respect to ten terms.

    Order is wheel X, contact minus edge, side Y, band Z (all mm), followed
    by the same six legacy axis terms as linearize. A shared mechanical
    offset is used once when converting the wheel to an edge. Reference
    tolerances are caller inputs and have no implied distribution.
    """
    axis: np.ndarray = _pose(spec["legacy_axis"])
    direction: np.ndarray = axis[:3, 0]
    rel: np.ndarray = np.array([wheel - offset, side, height]) - axis[:3, 3]
    if not np.isfinite(rel).all():
        raise ValueError("Nonfinite wheel reference")
    j: np.ndarray = np.r_[
        direction[0], -direction[0], direction[1:], -direction, np.cross(direction, rel)
    ]
    return float(direction @ rel), j
