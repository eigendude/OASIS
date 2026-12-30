################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""First-order vectors and rigid placements with shared square-root columns."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any

import numpy as np
from oasis_perception.spatial import Placement
from oasis_perception.spatial import skew
from oasis_perception.train.coordinates import rigid


def root(covariance: np.ndarray) -> np.ndarray:
    """Symmetric PSD root. Permit roundoff at a reused observation or seam."""
    c: np.ndarray = np.asarray(covariance, float)
    if c.ndim != 2 or not len(c) or c.shape[1] != len(c) or not np.isfinite(c).all():
        raise ValueError("Invalid covariance")
    # Backward error of a dense symmetric eigensolve grows with dimension
    tol: float = 16 * len(c) * np.finfo(float).eps * np.linalg.norm(c, np.inf)
    if np.max(abs(c - c.T)) > tol:
        raise ValueError("Asymmetric covariance")
    w, v = np.linalg.eigh((c + c.T) / 2)
    if w.min() < -tol:
        raise ValueError("Indefinite covariance")
    return (v * np.sqrt(w.clip(0))) @ v.T


@dataclass
class Estimate:
    """SI vector or parent-from-child pose with XYZ and fixed-axis rad errors.

    Each name identifies one ordered set of independent unit-variance
    coordinates across all consumers. Reuse the same columns for the same
    evidence. Unresolved terms prevent a claim of total covariance.
    """

    mean: np.ndarray
    factors: dict[str, np.ndarray] = field(default_factory=dict)
    unresolved: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        self.mean = np.asarray(self.mean, float)
        if self.mean.shape == (4, 4):
            rigid(self.mean)
        elif (
            self.mean.ndim != 1
            or not self.mean.size
            or not np.isfinite(self.mean).all()
        ):
            raise ValueError("Expected vector or transform")
        for name, a in self.factors.items():
            if (
                not name
                or a.ndim != 2
                or a.shape[0] != self.size
                or not a.shape[1]
                or not np.isfinite(a).all()
            ):
                raise ValueError("Invalid factor")

    @property
    def size(self) -> int:
        return 6 if self.mean.ndim == 2 else self.mean.size

    def cross(self, other: Estimate) -> np.ndarray:
        """Identified cross-covariance, conditional on unresolved effects."""
        c: np.ndarray = np.zeros((self.size, other.size))
        for name in sorted(self.factors.keys() & other.factors.keys()):
            c += self.factors[name] @ other.factors[name].T
        return c

    @property
    def covariance(self) -> np.ndarray | None:
        return None if self.unresolved else self.cross(self)

    def placement(self) -> Placement:
        return Placement(self.mean, sources=self.factors)

    def compose(self, child: Estimate) -> Estimate:
        for name in self.factors.keys() & child.factors.keys():
            if self.factors[name].shape != child.factors[name].shape:
                raise ValueError("Inconsistent factor columns")
        p: Placement = self.placement().compose(child.placement())
        return Estimate(p.matrix, p.sources, self.unresolved | child.unresolved)

    def inverse(self) -> Estimate:
        p: Placement = self.placement().inverse()
        return Estimate(p.matrix, p.sources, self.unresolved)

    def apply(self, point: Estimate) -> Estimate:
        r: np.ndarray = self.mean[:3, :3]
        d: np.ndarray = r @ point.mean
        return propagate(
            d + self.mean[:3, 3], (self, np.c_[np.eye(3), -skew(d)]), (point, r)
        )

    def select(self, indices: list[int]) -> Estimate:
        return propagate(self.mean[indices], (self, np.eye(self.size)[indices]))

    def record(self) -> dict[str, Any]:
        return {
            "mean": self.mean.tolist(),
            "factors": {k: v.tolist() for k, v in self.factors.items()},
            "unresolved": sorted(self.unresolved),
        }

    @classmethod
    def read(cls, data: dict[str, Any]) -> Estimate:
        return cls(
            np.array(data["mean"], float),
            {k: np.array(v, float) for k, v in data["factors"].items()},
            frozenset(data["unresolved"]),
        )


def propagate(mean: np.ndarray, *terms: tuple[Estimate, np.ndarray]) -> Estimate:
    """Sum derivatives by latent coordinate before forming any outer product."""
    factors: dict[str, np.ndarray] = {}
    unknown: set[str] = set()
    size: int = 6 if mean.shape == (4, 4) else mean.size
    for source, j in terms:
        if j.shape != (size, source.size) or not np.isfinite(j).all():
            raise ValueError("Invalid derivative")
        unknown.update(source.unresolved)
        for name, a in source.factors.items():
            b: np.ndarray = j @ a
            if name in factors:
                if factors[name].shape != b.shape:
                    raise ValueError("Inconsistent factor columns")
                b += factors[name]
            factors[name] = b
    return Estimate(mean, factors, frozenset(unknown))


def stack(*values: Estimate) -> Estimate:
    """Concatenate vectors without losing links to their original inputs."""
    mean: np.ndarray = np.concatenate([v.mean for v in values])
    blocks: list[np.ndarray] = np.split(
        np.eye(mean.size), np.cumsum([v.size for v in values[:-1]], dtype=int), axis=1
    )
    return propagate(mean, *zip(values, blocks))
