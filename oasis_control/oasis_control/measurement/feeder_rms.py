# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline branch observations. No changes to meter decoding or protection."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


Field = float | np.ndarray


def decode_pair(irms_word: int, full_scale_a: float) -> tuple[float, float]:
    """Compare installed signed Q15 with unsigned Q16 for one raw high word.

    Supply the effective full scale including device sensitivity correction.
    This function is inapplicable to ICODES, voltage, power or filtered means.
    """
    if not 0 <= irms_word < 65536 or not np.isfinite(full_scale_a) or full_scale_a <= 0:
        raise ValueError("Need an unsigned 16-bit IRMS field and positive scale")
    signed: int = irms_word if irms_word < 32768 else irms_word - 65536
    return signed * full_scale_a / 32768, irms_word * full_scale_a / 65536


def branch_rms(
    mean_a: Field,
    second_a2: Field,
    gain: Field,
    bias_a: Field,
    residual_a: Field,
) -> np.ndarray:
    """Predict indicated RMS in the candidate scale within one aperture.

    Inputs are signed time mean, raw second moment, positive sensitivity,
    signed intercept and zero-mean independent residual standard deviation.
    Broadcast shared gain and bias draws across windows. Apply any host
    average to the result. Finite-window scatter is a separate uncertainty.
    """
    mean, m2, g, b, sd = np.broadcast_arrays(
        mean_a, second_a2, gain, bias_a, residual_a
    )
    spread: np.ndarray = m2 - mean**2
    if (
        not all(np.all(np.isfinite(x)) for x in (mean, m2, g, b, sd))
        or np.any(g <= 0)
        or np.any(sd < 0)
        or np.any(m2 < 0)
        or np.any(spread < -1e-12 * m2)
    ):
        raise ValueError("Inconsistent branch moments or sensor parameters")
    return np.sqrt((g * mean + b) ** 2 + g**2 * np.maximum(spread, 0) + sd**2)


def possible_rms(
    indicated_a: Field,
    mean_fraction: Field,
    gain: Field,
    bias_a: Field,
    residual_a: Field,
) -> np.ndarray:
    """Return both nonnegative physical RMS solutions, NaN where impossible.

    mean_fraction is the assumed signed mean divided by physical RMS.
    These are conditional roots for a single population moment. They are
    neither confidence bounds nor an inverse for a host moving average.
    """
    y, ratio, g, b, sd = np.broadcast_arrays(
        indicated_a, mean_fraction, gain, bias_a, residual_a
    )
    if (
        not all(np.all(np.isfinite(x)) for x in (y, ratio, g, b, sd))
        or np.any(np.abs(ratio) > 1)
        or np.any(y < 0)
        or np.any(g <= 0)
        or np.any(sd < 0)
    ):
        raise ValueError("Invalid conditional RMS observation")
    cross: np.ndarray = b * ratio
    discriminant: np.ndarray = y**2 - sd**2 - b**2 * (1 - ratio**2)
    distance: np.ndarray = np.sqrt(np.maximum(discriminant, 0))
    roots: np.ndarray = (np.stack((-distance, distance)) - cross) / g
    return np.where((discriminant >= 0) & (roots >= 0), roots, np.nan)


@dataclass(frozen=True)
class MeterReceipt:
    """One raw branch report in the owner's wall-clock domain."""

    scan_ns: int
    published_ns: int
    received_ns: int | None
    admitted_ns: int | None

    def available(self, deadline_ns: int) -> bool:
        """Require a witnessed intake. A publication alone cannot qualify."""
        return (
            self.received_ns is not None
            and self.admitted_ns is not None
            and 0
            < self.scan_ns
            <= self.published_ns
            <= self.received_ns
            <= self.admitted_ns
            <= deadline_ns
        )

    def support(self, integration_ns: int) -> tuple[int, int]:
        """Possible support if the latest completed window was read.

        For continuous contiguous windows the latest completion is at
        most one window old at readout. The read lies between the scan
        stamp and publication. A stale register invalidates this premise.
        """
        if integration_ns <= 0 or not 0 < self.scan_ns <= self.published_ns:
            raise ValueError("Invalid scan or aperture")
        return self.scan_ns - 2 * integration_ns, self.published_ns
