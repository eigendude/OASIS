################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Block residuals for offline geometric calibration using NumPy."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np


Residual = Callable[..., np.ndarray]


def whitener(sigma: np.ndarray, common: np.ndarray) -> np.ndarray:
    """Whiten independent standard deviations plus shared factor columns.

    Stack residuals in measurement order. Each column of common is the
    displacement due to one unit-variance source, in the same units as sigma.
    Use a single stack or one latent parameter for a source spanning factors.
    """
    if (
        sigma.ndim != 1
        or not len(sigma)
        or not np.isfinite(sigma).all()
        or np.any(sigma <= 0)
        or common.ndim != 2
        or len(common) != len(sigma)
        or not np.isfinite(common).all()
    ):
        raise ValueError("Invalid noise model")
    independent: np.ndarray = np.asarray(sigma, dtype=float)
    shared: np.ndarray = np.asarray(common, dtype=float)
    cov: np.ndarray = np.diag(independent**2) + shared @ shared.T
    return np.linalg.solve(np.linalg.cholesky(cov), np.eye(len(sigma)))


@dataclass(frozen=True)
class Linearization:
    """Local information in dimensionless parameter coordinates."""

    singular: np.ndarray  # Singular values, descending
    weak: np.ndarray  # Parameter displacement for weakest unit scaled vector
    null: np.ndarray  # Rows span unresolved physical parameter directions
    covariance: np.ndarray | None  # Conditional covariance in input units squared


def information(jac: np.ndarray, scales: np.ndarray, rtol: float) -> Linearization:
    """Inspect a whitened Jacobian. Refuse covariance with unresolved modes.

    Scales convert dimensionless steps to physical units per column. The
    rank threshold is relative to the largest singular value. The inverse
    information assumes the supplied noise model and local linearity. For a
    robust fit this is conditional on fixed weights, not empirical coverage.
    """
    if (
        jac.ndim != 2
        or not min(jac.shape)
        or not np.isfinite(jac).all()
        or scales.shape != (jac.shape[1],)
        or not np.isfinite(scales).all()
        or np.any(scales <= 0)
        or not 0 < rtol < 1
    ):
        raise ValueError("Invalid Jacobian, scales or rank threshold")
    s: np.ndarray
    v: np.ndarray
    _, s, v = np.linalg.svd(jac * scales, full_matrices=jac.shape[0] < jac.shape[1])
    rank: int = int(np.count_nonzero(s > rtol * s[0]))
    physical: np.ndarray = v * scales
    covariance: np.ndarray | None = None
    if rank == len(scales):
        root: np.ndarray = physical.T / s
        covariance = root @ root.T
    return Linearization(s, physical[-1], physical[rank:], covariance)


@dataclass(frozen=True)
class _Factor:
    blocks: tuple[slice, ...]
    error: Residual
    size: int


class Bundle:
    """Least-squares residual and Jacobian with named parameter blocks.

    Each callback returns a fixed length, whitened vector and consumes
    only its declared blocks. Omit fixed gauge coordinates. Use local
    rotation vectors and translations for rigid transforms. Bounds, loss
    and the optimization algorithm belong to the caller.
    """

    def __init__(self) -> None:
        self._blocks: dict[str, slice] = {}
        self._factors: list[_Factor] = []
        self._initial: np.ndarray = np.empty(0)
        self._steps: np.ndarray = np.empty(0)
        self._rows: int = 0

    @property
    def initial(self) -> np.ndarray:
        return self._initial.copy()

    def block(self, name: str, value: np.ndarray, steps: np.ndarray) -> slice:
        """Register one initial vector and absolute central difference steps."""
        if (
            not name
            or name in self._blocks
            or value.ndim != 1
            or not len(value)
            or value.shape != steps.shape
            or np.any(steps <= 0)
            or not np.isfinite(value).all()
            or not np.isfinite(steps).all()
        ):
            raise ValueError("Invalid or duplicate block")
        section: slice = slice(len(self._initial), len(self._initial) + len(value))
        self._blocks[name] = section
        self._initial = np.concatenate((self._initial, value))
        self._steps = np.concatenate((self._steps, steps))
        return section

    def factor(self, names: tuple[str, ...], error: Residual) -> None:
        """Add one measurement group or prior. Inputs must be distinct."""
        if not names or len(names) != len(set(names)):
            raise ValueError("Invalid dependencies")
        parts: tuple[slice, ...] = tuple(self._blocks[n] for n in names)
        size: int = self._evaluate(error, self._initial, parts).size
        self._factors.append(_Factor(parts, error, size))
        self._rows += size

    @staticmethod
    def _evaluate(
        error: Residual, x: np.ndarray, parts: tuple[slice, ...]
    ) -> np.ndarray:
        v: np.ndarray = np.asarray(error(*(x[s] for s in parts)), dtype=float)
        if v.ndim != 1 or not v.size or not np.isfinite(v).all():
            raise ValueError("Expected nonempty finite residual vector")
        # A prior may return a view into the differentiation buffer
        return v.copy()

    def _check(self, x: np.ndarray) -> None:
        if not self._rows or x.shape != self._initial.shape or not np.isfinite(x).all():
            raise ValueError("Invalid state or empty bundle")

    def residual(self, x: np.ndarray) -> np.ndarray:
        self._check(x)
        result: list[np.ndarray] = []
        f: _Factor
        for f in self._factors:
            value: np.ndarray = self._evaluate(f.error, x, f.blocks)
            if len(value) != f.size:
                raise ValueError("Residual size changed")
            result.append(value)
        return np.concatenate(result)

    def jacobian(self, x: np.ndarray) -> np.ndarray:
        """Evaluate just the incident factors per column, returning dense rows."""
        self._check(x)
        a: np.ndarray = np.zeros((self._rows, len(x)))
        q: np.ndarray = x.astype(float)
        row: int = 0
        f: _Factor
        for f in self._factors:
            block: slice
            for block in f.blocks:
                i: int
                for i in range(block.start, block.stop):
                    h: float = self._steps[i]
                    q[i] = x[i] + h
                    plus: np.ndarray = self._evaluate(f.error, q, f.blocks)
                    q[i] = x[i] - h
                    minus: np.ndarray = self._evaluate(f.error, q, f.blocks)
                    q[i] = x[i]
                    if len(plus) != f.size or len(minus) != f.size:
                        raise ValueError("Residual size changed")
                    a[row : row + f.size, i] = (plus - minus) / (2 * h)
            row += f.size
        return a
