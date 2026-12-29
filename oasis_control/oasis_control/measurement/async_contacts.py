# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Offline exposure timing and joint likelihood for direct contact positions."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import isfinite

import numpy as np


# Signed SI loading on a unit-variance latent identified across all samples
Factors = tuple[tuple[str, float], ...]


@dataclass(frozen=True)
class Exposure:
    """One original exposure before codec and detector fan-out.

    channel identifies the physical sensor, including color versus depth.
    epoch identifies its generation, sequence the original capture number.
    stamp_ns and pivot_ns share a source time base. The pivot maps to
    mapped_ns on the comparison clock. drift is fractional rate error
    (mapped seconds per source second minus one). center_s is the signed
    offset from the mapped stamp to integration center at the reference row.
    rows is signed displacement from that row, line_s signed seconds per row,
    width_s the positive integration time. All corrections use mapped seconds.

    jitter_s is independent timing SD. clock, rate and readout are common
    loadings in seconds, fractional rate and seconds per row respectively.
    Supply only characterized values. Unknown corrections require separate
    scenarios outside this likelihood.
    """

    channel: str
    epoch: str
    sequence: int
    stamp_ns: int
    pivot_ns: int
    mapped_ns: int
    drift: float
    center_s: float
    rows: float
    line_s: float
    width_s: float
    jitter_s: float
    clock: Factors = ()
    rate: Factors = ()
    readout: Factors = ()

    def __post_init__(self) -> None:
        """Check source precision, aperture and timing units."""
        if (
            not self.channel
            or not self.epoch
            or any(
                type(n) is not int
                for n in (self.sequence, self.stamp_ns, self.pivot_ns, self.mapped_ns)
            )
        ):
            raise ValueError("invalid source or counter")
        if (
            self.sequence < 0
            or self.width_s <= 0
            or self.jitter_s < 0
            or self.drift <= -1
        ):
            raise ValueError("invalid aperture or clock")
        if not all(
            isfinite(x)
            for x in (
                self.drift,
                self.center_s,
                self.rows,
                self.line_s,
                self.width_s,
                self.jitter_s,
            )
        ):
            raise ValueError("nonfinite timing")

    def center(self, origin_ns: int) -> float:
        """Seconds from an integer epoch on the comparison clock."""
        if type(origin_ns) is not int:
            raise ValueError("integer epoch required")
        delta: int = self.stamp_ns - self.pivot_ns
        return (
            (self.mapped_ns - origin_ns + delta) * 1e-9
            + delta * 1e-9 * self.drift
            + self.center_s
            + self.line_s * self.rows
        )

    def common(self) -> Factors:
        """Additive timing perturbations in seconds, before coalescing."""
        dt: float = (self.stamp_ns - self.pivot_ns) * 1e-9
        return (
            *self.clock,
            *((key, x * dt) for key, x in self.rate),
            *((key, x * self.rows) for key, x in self.readout),
        )


@dataclass(frozen=True)
class Contact:
    """A selected direct localization and its linearized error model.

    exposure references the original sensor capture. position_m is signed
    rear chainage. variance_m2 is positive conditional frame variance.
    velocity_m_s is the timing derivative of aperture-averaged position.
    geometry holds signed common spatial error loadings in meters.
    Systematic bounds and ambiguous modes are excluded from this Gaussian.
    """

    exposure: Exposure
    position_m: float
    variance_m2: float
    velocity_m_s: float
    geometry: Factors = ()


@dataclass(frozen=True)
class Likelihood:
    """Aligned direct rows with conditional noise and persistent factors.

    center_s, width_s, position_m and independent_m2 are vectors in input
    order. loading_m has one column per name, aligned across experiments
    by factor identity. Include each column once, as a state or covariance.
    """

    center_s: np.ndarray
    width_s: np.ndarray
    position_m: np.ndarray
    independent_m2: np.ndarray
    names: tuple[str, ...]
    loading_m: np.ndarray

    def covariance(self) -> np.ndarray:
        """Marginal spatial covariance in square meters."""
        return np.diag(self.independent_m2) + self.loading_m @ self.loading_m.T


def assemble(rows: Sequence[Contact], origin_ns: int) -> Likelihood:
    """Build a joint likelihood without selecting among duplicate images."""
    if not rows:
        raise ValueError("empty exposure sequence")
    seen: set[tuple[str, str, int]] = set()
    stamps: set[tuple[str, str, int]] = set()
    columns: dict[str, np.ndarray] = {}
    variances: list[float] = []
    for i, row in enumerate(rows):
        e: Exposure = row.exposure
        identity: tuple[str, str, int] = (e.channel, e.epoch, e.sequence)
        stamp: tuple[str, str, int] = (e.channel, e.epoch, e.stamp_ns)
        if identity in seen or stamp in stamps:
            raise ValueError("reused exposure or conflicting identity")
        seen.add(identity)
        stamps.add(stamp)
        if row.variance_m2 <= 0 or not all(
            isfinite(x) for x in (row.variance_m2, row.position_m, row.velocity_m_s)
        ):
            raise ValueError("invalid localization")
        variances.append(row.variance_m2 + (row.velocity_m_s * e.jitter_s) ** 2)
        for factors, multiplier in (
            (row.geometry, 1.0),
            (e.common(), row.velocity_m_s),
        ):
            for key, value in factors:
                if not key or not isfinite(value):
                    raise ValueError("invalid shared error")
                if key not in columns:
                    columns[key] = np.zeros(len(rows))
                columns[key][i] += value * multiplier
    names: tuple[str, ...] = tuple(sorted(columns))
    return Likelihood(
        np.array([r.exposure.center(origin_ns) for r in rows]),
        np.array([r.exposure.width_s for r in rows]),
        np.array([r.position_m for r in rows]),
        np.array(variances),
        names,
        (
            np.column_stack([columns[k] for k in names])
            if names
            else np.zeros((len(rows), 0))
        ),
    )
