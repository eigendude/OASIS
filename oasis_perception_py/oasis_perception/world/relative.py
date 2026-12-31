################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Physical error transport after correspondence and registration validation."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np
from oasis_perception.train.rear_uncertainty import PARAMETERS
from oasis_perception.train.rear_uncertainty import _unproject
from oasis_perception.train.rear_uncertainty import linearize

from .factors import Estimate
from .factors import propagate
from .factors import stack
from .rail import speed
from .travel import Exposure
from .travel import Reading


@dataclass(frozen=True)
class Travel:
    """Calibrated or diagnostic joint sample in SI.

    Mean order is contact A, contact B, rear A, rear B, displacement and
    secant m/s. station_columns defines the geometric Jacobian inputs.
    Scale experiments are independent of the supplied physical noise model.
    """

    joint: Estimate
    derivative: np.ndarray
    sensitivity: dict[str, np.ndarray]


def constraint(
    start: Exposure | None,
    end: Exposure,
    value: Estimate,
    *,
    stochastic_basis: str,
    bounds: Mapping[str, float],
) -> Reading:
    """Convert a supported scalar, retaining shared columns and original bounds.

    The intake owner verifies the noise model and its ordered basis. Pass
    joint.select([0]) or [1] for contact and [4] for LK once per pair.
    Never pass the derivative experiment, rear coordinate or pair speed.
    """
    if stochastic_basis != "calibrated" or value.mean.shape != (1,):
        raise ValueError("Need a calibrated scalar after validation")
    return Reading(
        start,
        end,
        float(value.mean[0]),
        {k: tuple(a[0]) for k, a in value.factors.items()},
        value.unresolved,
        bounds,
    )


def station_columns() -> tuple[str, ...]:
    """Original local units of rear_uncertainty plus px, px, px, mm."""
    return PARAMETERS + ("u_b", "v_b", "dx", "contact_offset")


def station(
    spec: dict[str, Any],
    a: tuple[float, float],
    b: tuple[float, float],
    dx: float,
    elapsed: Estimate,
    errors: Estimate,
) -> Travel:
    """One held native camera. Never refit the shift from the two panels.

    errors contains zero-mean signed perturbations in station_columns
    order. Use the shared cross terms of both raw panels and dx. elapsed
    is the actual sensor interval in seconds, including clock effects.
    """
    n: int = len(station_columns())
    if (
        errors.mean.shape != (n,)
        or np.any(errors.mean)
        or elapsed.mean.shape != (1,)
        or not np.isfinite(dx)
    ):
        raise ValueError("Expected centred optical error model and scalar elapsed")
    start, j0 = linearize(spec, *a)
    end, j1 = linearize(spec, *b)
    eye: np.ndarray = np.eye(n)
    ia: np.ndarray = eye[:-4]
    ib: np.ndarray = ia.copy()
    ib[:2] = eye[-4:-2]
    ja: np.ndarray = j0 @ ia
    jb: np.ndarray = j1 @ ib
    side: float = float((start[1] + end[1]) / 2)
    ds: np.ndarray = (ja[1] + jb[1]) / 2
    shift, gradient = edge_motion(spec, a[0], dx, side * 0.001, ds * 0.001)
    offset: float = spec["edge_to_contact_mm"]
    mean: np.ndarray = (
        np.array([start[0] + offset, end[0] + offset, start[2], end[2], shift * 1000])
        * 0.001
    )
    derivative: np.ndarray = (
        np.stack([ja[0] + eye[-1], jb[0] + eye[-1], ja[2], jb[2], gradient * 1000])
        * 0.001
    )
    values: Estimate = propagate(mean, (errors, derivative))
    if not errors.factors:
        values.unresolved |= {"missing optical error model"}
    delta: Estimate = values.select([4])
    velocity: Estimate = speed(Estimate(np.zeros(1)), delta, elapsed)
    # This derivative is a stress test only. No pixel variance is added.
    test: np.ndarray = np.array(
        [derivative[4, -2], derivative[4, -2] / elapsed.mean[0]]
    )
    return Travel(stack(values, velocity), derivative, {"one_pixel": test})


def projected_flow(shift: Estimate, ego: Estimate, tangent: Estimate) -> Estimate:
    """Project two-dimensional pixel motion onto a moving camera tangent.

    Positive tangent follows unwrapped travel in px/m. Inputs carry the
    signed factors of the two camera poses, hull, lens and feature motion.
    """
    if any(q.mean.shape != (2,) for q in (shift, ego, tangent)):
        raise ValueError("Expected two image axes")
    t: np.ndarray = tangent.mean
    v: np.ndarray = shift.mean - ego.mean
    denom: float = float(t @ t)
    if denom <= 0:
        raise ValueError("No along-track projection")
    s: float = float(v @ t / denom)
    j: np.ndarray = t[None, :] / denom
    return propagate(
        np.array([s]),
        (shift, j),
        (ego, -j),
        (tangent, (v - 2 * s * t)[None, :] / denom),
    )


def edge_motion(
    spec: dict[str, Any],
    first_u: float,
    dx: float,
    side_m: float,
    side_derivative: np.ndarray | None = None,
) -> tuple[float, np.ndarray]:
    """Signed ds in m and derivative given the mean metric side plane.

    Hold the externally provided side fixed unless its Jacobian in m
    is supplied. This permits direct checks of mock panels. Do not
    substitute such a partial derivative for the joint station model.
    """
    n: int = len(station_columns())
    if not np.isfinite([first_u, dx, side_m]).all():
        raise ValueError("Nonfinite flow")
    eye: np.ndarray = np.eye(n)
    ia: np.ndarray = eye[:-4]
    ds: np.ndarray = np.zeros(n) if side_derivative is None else side_derivative * 1000
    if ds.shape != (n,) or not np.isfinite(ds).all():
        raise ValueError("Invalid side derivative")
    side: float = side_m * 1000
    pose: np.ndarray = np.linalg.inv(spec["camera_from_T0_mm"])
    origin: np.ndarray = pose[:3, 3]
    # Same physical J0 pivot as the absolute panel derivative
    do: np.ndarray = (
        ia[16:19] - ia[22:25] + np.cross((origin - [0, 168, 19.2]), ia[25:28].T).T
    )

    def at(u: float, du: np.ndarray) -> tuple[float, np.ndarray]:
        # Project the LK shift on the mean side, at the edge centroid row
        pixel: np.ndarray = np.array([u, 291.5 + spec["panel_shift_px"]])
        dp: np.ndarray = np.zeros((2, len(PARAMETERS)))
        dp[0, 0] = 1.0
        p, j = _unproject(pixel, dp, np.asarray(spec["K"]), np.asarray(spec["D"]))
        mapping: np.ndarray = ia.copy()
        mapping[0] = du
        ray: np.ndarray = pose[:3, :3] @ p
        dr: np.ndarray = (
            pose[:3, :3] @ j @ mapping + np.cross(ray, (ia[25:28] - ia[19:22]).T).T
        )
        if abs(ray[1]) < 1e-10:
            raise ValueError("Grazing flow ray")
        distance: float = (side - origin[1]) / ray[1]
        if distance <= 0:
            raise ValueError("Unsupported flow ray")
        grad: np.ndarray = (
            do[0] + distance * dr[0] + ray[0] * (ds - do[1] - distance * dr[1]) / ray[1]
        )
        return origin[0] + distance * ray[0], grad

    x, l = at(first_u, eye[0])
    y, r = at(first_u + dx, eye[0] + eye[-2])
    return (y - x) * 0.001, (r - l) * 0.001


def effective_time(
    header_correction: Estimate,
    row: Estimate,
    line_period: Estimate,
    duration: Estimate,
    centroid: Estimate,
) -> Estimate:
    """Seconds from header to the feature's effective exposure.

    Supply the first-row start correction (including clock alignment),
    readout row index, seconds per row, integration seconds and intensity
    centroid as a fraction of integration. Use the known readout direction.
    A symmetric shutter has centroid 1/2 only under symmetric weighting.
    Unknown exposure response, differential timing within one feature set
    and intra-frame acceleration must remain explicit unresolved effects.
    """
    terms = header_correction, row, line_period, duration, centroid
    if any(t.mean.shape != (1,) for t in terms):
        raise ValueError("Expected scalar timing inputs")
    t, r, l, d, c = (float(x.mean[0]) for x in terms)
    if r < 0 or l < 0 or d <= 0 or not 0 <= c <= 1:
        raise ValueError("Unsupported shutter model")
    return propagate(
        np.array([t + r * l + d * c]),
        *(
            (term, np.array([[j]]))
            for term, j in zip(terms, (1.0, l, r, c, d), strict=True)
        ),
    )
