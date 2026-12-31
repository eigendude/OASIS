################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exact, small prospective wheel designs. No candidate is an observation."""

from __future__ import annotations

from itertools import combinations

import numpy as np

from .codec import Record


MARKS: tuple[int, ...] = (120, 128, 144, 160, 176, 192, 208, 144)
SITES: tuple[str, ...] = ("120", "128", "144", "160", "176", "192", "208", "return")
# Normalize the longitudinal coordinate about midspan, half range 44 mm
X: np.ndarray = (np.asarray(MARKS) - 164.0) / 44.0


def basis(modes: list[str]) -> np.ndarray:
    """Dimensionless sensitivity at the original eight observations."""
    columns: dict[str, np.ndarray] = {
        "bias": np.ones(8),
        "scale": X,
        "bow": X**2,
        "return": np.eye(8)[-1],
        **{f"local_{s}": v for s, v in zip(SITES, np.eye(8))},
    }
    if len(set(modes)) != len(modes) or not set(modes) <= columns.keys():
        raise ValueError("Unrecognized or duplicate physical mode")
    return np.column_stack([columns[m] for m in modes]) if modes else np.zeros((8, 0))


def design(
    modes: list[str],
    factors: np.ndarray,
    limit_mm: float,
    condition_limit: float,
    available: tuple[str, ...] = SITES,
    redundant: bool = False,
) -> Record:
    """Minimize count then worst bounded prediction then conditioning.

    Columns are signed sensitivities to unit-box latents in mm. No
    distribution, independence or inverse-scatter weighting is assumed.
    Redundancy optionally requires estimability after any one deletion.
    """
    h: np.ndarray = basis(modes)
    if (
        factors.ndim != 2
        or factors.shape[0] != 8
        or not factors.shape[1]
        or not np.isfinite(factors).all()
        or not np.isfinite([limit_mm, condition_limit]).all()
        or limit_mm <= 0
        or condition_limit < 1
        or not set(available) <= set(SITES)
        or len(set(available)) != len(available)
    ):
        raise ValueError("Invalid reference design")
    if not modes:
        return {"action": "automatic", "sites": [], "rank": 0}
    eligible: list[int] = [i for i, s in enumerate(SITES) if s in available]
    n: int = len(modes)
    failures: dict[str, int] = {"rank": 0, "condition": 0, "budget": 0, "redundancy": 0}
    best_bound: float | None = None
    for size in range(1, len(eligible) + 1):
        best: Record | None = None
        for subset in combinations(eligible, size):
            rows: list[int] = list(subset)
            a: np.ndarray = h[rows]
            if np.linalg.matrix_rank(a) < n:
                failures["rank"] += 1
                continue
            cond: float = float(np.linalg.cond(a))
            if cond > condition_limit:
                failures["condition"] += 1
                continue
            if redundant and (
                size == n
                or any(
                    np.linalg.matrix_rank(np.delete(a, i, axis=0)) < n
                    for i in range(size)
                )
            ):
                failures["redundancy"] += 1
                continue
            # Map actual signed effects through the entire estimation map
            propagated: np.ndarray = (
                h @ np.linalg.pinv(a, rcond=1.0e-15) @ factors[rows]
            )
            bound: float = float(np.abs(propagated).sum(axis=1).max())
            if not np.isfinite(bound):
                raise ValueError("Unbounded propagation")
            best_bound = bound if best_bound is None else min(bound, best_bound)
            if bound > limit_mm:
                failures["budget"] += 1
                continue
            if best is None or (bound, cond) < (best["bound_mm"], best["condition"]):
                best = {
                    "action": "one" if size == 1 else "full" if size == 8 else "subset",
                    "modes": modes,
                    "sites": [SITES[i] for i in rows],
                    "bound_mm": bound,
                    "condition": cond,
                    "rank": n,
                    "signed_mm": propagated.tolist(),
                }
        if best is not None:
            return {**best, "excluded": failures}
    return {
        "action": "hold",
        "modes": modes,
        "sites": [],
        "excluded": failures,
        "best_bound_mm": best_bound,
        "observable_rank": int(np.linalg.matrix_rank(h[eligible])) if eligible else 0,
    }


def verify_plan(
    plan: Record,
    observed_mm: dict[str, float],
    factors: np.ndarray,
    acceptance_mm: float,
) -> Record:
    """Verify independent stationary differences for a frozen proposed design.

    Predict the uncorrected discrepancy. A fitted bias is never subtracted
    from a producer. Check observed residuals against the same signed box.
    """
    sites: list[str] = plan["sites"]
    if plan["action"] not in ("one", "subset", "full") or set(observed_mm) != set(
        sites
    ):
        raise ValueError("Missing independent reference or unplanned design")
    modes: list[str] = plan["modes"]
    h: np.ndarray = basis(modes)
    selected: list[int] = [SITES.index(s) for s in sites]
    a: np.ndarray = h[selected]
    y: np.ndarray = np.asarray([observed_mm[s] for s in sites], float)
    if (
        len(set(sites)) != len(sites)
        or np.linalg.matrix_rank(a) != len(modes)
        or not np.isfinite(y).all()
        or not np.isfinite(acceptance_mm)
        or acceptance_mm <= 0
        or factors.shape[0] != len(SITES)
        or not np.isfinite(factors).all()
    ):
        raise ValueError("Invalid reference evidence")
    gain: np.ndarray = h @ np.linalg.pinv(a, rcond=1.0e-15)
    prediction: np.ndarray = gain @ y
    shared: np.ndarray = gain @ factors[selected]
    if not np.allclose(shared, plan["signed_mm"], rtol=0, atol=1.0e-12):
        raise ValueError("Design effects changed")
    bound: np.ndarray = np.abs(shared).sum(axis=1)
    inconsistency: np.ndarray = np.abs(y - prediction[selected]) - np.abs(
        factors[selected] - shared[selected]
    ).sum(axis=1)
    return {
        "consistent": bool(inconsistency.max() <= 1.0e-12),
        "within_budget": bool(np.all(np.abs(prediction) + bound <= acceptance_mm)),
        "prediction_mm": prediction.tolist(),
        "radius_mm": bound.tolist(),
        "release": False,
    }
