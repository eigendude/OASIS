################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline sensitivity of labelled points and unlabelled running edges."""

from __future__ import annotations

import numpy as np

from .codec import Record
from .geometry import check
from .geometry import numbers
from .loading import observable


def head_row(projection: np.ndarray, side: int) -> np.ndarray:
    """Rail-normal pixels per unit lateral, vertical and cross-level change.

    Supply d(u,v)/d(x,y,z) in local orthonormal material axes. X is
    tangent, +Y points to side +1 and +Z is up. Cross-level is the +Y
    head height minus the opposite height, in the same units as XYZ.
    Only use on a visible, locally regular and associated running edge.
    """
    j: np.ndarray = numbers(projection, (2, 3))
    check(side in (-1, 1), "Missing head identity")
    tangent: np.ndarray = j[:, 0]
    length: float = float(np.linalg.norm(tangent))
    check(0 < length < np.inf, "Undefined projected tangent")
    # Eliminate motion along the edge, even for vertical image lines
    normal: np.ndarray = np.array([-tangent[1], tangent[0]]) / length
    lateral, lift = normal @ j[:, 1:]
    # A symmetric change at constant mean height splits equally
    return np.array([lateral, lift, side * lift / 2])


def resolution(measured: np.ndarray, required: np.ndarray | None = None) -> Record:
    """Worst linear gain from joint pixel error to a requested contrast.

    Rows of measured are visible signed sensitivities, one per independent
    pixel coordinate. Columns include any unrestrained nuisance directions.
    Rows of required map these same modes into outputs of interest, default
    all modes. Use comparable units within each norm. No distribution or
    physical error budget is inferred. A hidden output has no finite gain.
    """
    check(measured.ndim == 2, "Expected a matrix of pixel sensitivities")
    target: np.ndarray = np.eye(measured.shape[1]) if required is None else required
    result: Record = observable(measured, target)
    # Keep exactly the singular modes used by the qualification rank test.
    # Left singular vectors preserve the Euclidean perturbation norm.
    _, singular, vh = np.linalg.svd(measured, full_matrices=False)
    rank: int = result["rank"]
    if rank == measured.shape[1]:
        result["required_rank"] = rank
    else:
        # Compare row directions at unit scale. A small output unit must
        # never conceal a wholly unsupported contrast in a large stack.
        scales: np.ndarray = np.max(abs(target), axis=1, keepdims=True)
        directions: np.ndarray = target / np.where(scales > 0, scales, 1)
        basis: np.ndarray = vh[:rank] if rank else np.zeros_like(vh[:1])
        support: Record = observable(basis, directions)
        result["hidden_mode"] = support["hidden_mode"]
        result["required_rank"] = support["required_rank"]
    result["singular"] = singular.tolist()
    result["gain"] = None
    if not result["hidden_mode"]:
        result["gain"] = (
            float(np.linalg.norm((target @ vh[:rank].T) / singular[:rank], 2))
            if rank
            else 0.0
        )
    return result
