################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check exported transforms and reproject witnesses, never estimate a pose."""

from __future__ import annotations

from typing import Any

import numpy as np
from oasis_perception.train.rear_uncertainty import wheel_reference

from .codec import Record


J76: str = "82df62189e373a4999d15475155ee4b2adfe829083510337bef37134750d01a1"
LENS: str = "15424280070ca34dc3e6f324fcd563ae788ca4f89ca11aef95b120e255b06ab9"


def check(ok: object, reason: str) -> None:
    if not ok:
        raise ValueError(reason)


def numbers(value: Any, shape: tuple[int, ...]) -> np.ndarray:
    a: np.ndarray = np.asarray(value)
    check(
        a.dtype.kind in "iuf" and a.shape == shape and np.isfinite(a).all(),
        "Missing or invalid numerical evidence",
    )
    return a.astype(float)


def rigid(raw: Any) -> np.ndarray:
    m: np.ndarray = numbers(raw, (4, 4))
    r: np.ndarray = m[:3, :3]
    # Roundoff tolerance on a dimensionless orthogonal matrix
    check(
        np.array_equal(m[3], [0, 0, 0, 1])
        and np.linalg.det(r) > 0
        and np.allclose(r.T @ r, np.eye(3), rtol=0, atol=1e-7),
        "Non-rigid export",
    )
    return m


def transforms(spec: Record) -> tuple[np.ndarray, np.ndarray]:
    """Separate wall-derived camera from the local railway in survey mm."""
    c: np.ndarray = rigid(spec["camera_from_survey_mm"])
    t: np.ndarray = rigid(spec["survey_from_track_mm"])
    check(spec["survey"] == J76 and spec["size"] == [640, 480], "Survey or mode")
    check(np.allclose(t[2], [0, 0, 1, 0], rtol=0, atol=1e-9), "Track not planar")
    check(
        np.allclose(c @ t, rigid(spec["camera_from_T0_mm"]), rtol=0, atol=1e-8),
        "Contradictory projection or double placement",
    )
    return c, t


def project(spec: Record, xyz_mm: Any, wall: bool = False) -> np.ndarray:
    """Project track points or fixed survey points through the Brown lens."""
    c, t = transforms(spec)
    p: np.ndarray = numbers(xyz_mm, (len(xyz_mm), 3))
    k: np.ndarray = numbers(spec["K"], (3, 3))
    check(
        min(k[0, 0], k[1, 1]) > 0
        and np.array_equal(k[2], [0, 0, 1])
        and k[0, 1] == k[1, 0] == 0,
        "Camera matrix",
    )
    k1, k2, p1, p2, k3 = numbers(spec["D"], (5,))
    a: np.ndarray = c if wall else c @ t
    u, v, w = a[:3, :3] @ p.T + a[:3, 3:4]
    check(len(w) > 0 and min(w) > 0, "Empty or behind camera")
    x, y = u / w, v / w
    r: np.ndarray = x * x + y * y
    g: np.ndarray = 1 + r * (k1 + r * (k2 + r * k3))
    distorted: np.ndarray = np.column_stack(
        (
            x * g + 2 * p1 * x * y + p2 * (r + 2 * x * x),
            y * g + 2 * p2 * x * y + p1 * (r + 2 * y * y),
        )
    )
    result: np.ndarray = distorted @ k[:2, :2] + k[:2, 2]
    check(np.isfinite(result).all() and min(g) > 0, "Invalid distortion")
    return result


def transfer(spec: Record, wheel_mm: float) -> Record:
    """Return the projected edge at band height, never a new label or fix."""
    offset: float = spec["edge_to_contact_mm"]
    # Station rail top plus upper band height, in mm
    z: float = 19.2 + 88.0
    rear, j = wheel_reference(spec, wheel_mm, offset, 187.0, z)
    # All extrema of the original conditional alignment and side box
    corners: list[list[float]] = [
        [wheel_mm + dx - offset, y, z] for dx in (-2.0, 2.0) for y in (171.0, 193.0)
    ]
    limits: list[float] = [
        rear + j[0] * (x + offset - wheel_mm) + j[2] * (y - 187.0)
        for x, y, _ in corners
    ]
    uv: np.ndarray = project(spec, [[wheel_mm - offset, 187.0, z], *corners])
    return {
        "rear_mm": rear,
        "box_mm": [float(min(limits)), float(max(limits))],
        "uv": uv[0].tolist(),
        "corners_px": uv[1:].tolist(),
        "jacobian": j.tolist(),
        "in_frame": bool(np.all((uv >= 0) & (uv < spec["size"]))),
        "fresh": False,
    }
