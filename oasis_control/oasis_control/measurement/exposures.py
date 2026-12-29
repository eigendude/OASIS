################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Paired offline thinning and time-correlated camera errors for one epoch."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ExposureSequence:
    """Ordered physical exposures for a single camera and continuous clock.

    Supply original sequence numbers before rejecting missing detections.
    Use the original recorded order when sender frame numbers are missing.
    The resulting parity then concerns recorded exposures only.
    """

    epoch: str
    ns: tuple[int, ...]
    sequence: tuple[int, ...]

    def __post_init__(self) -> None:
        """Reject ambiguous clock and sequence ordering."""
        if not self.epoch or not self.ns or len(self.ns) != len(self.sequence):
            raise ValueError("missing epoch or unmatched clocks")
        for a in (self.ns, self.sequence):
            if any(type(t) is not int or t < 0 for t in a) or any(
                l >= r for l, r in zip(a, a[1:])
            ):
                raise ValueError("unordered or reused exposure")

    def subset(self, parity: int | None = None) -> tuple[int, ...]:
        """Return original indices. A pair shares one experiment identity."""
        if parity is None:
            return tuple(range(len(self.ns)))
        if type(parity) is not int or parity not in (0, 1):
            raise ValueError("expected even or odd parity")
        return tuple(i for i, n in enumerate(self.sequence) if n % 2 == parity)

    def elapsed(self, origin_ns: int) -> np.ndarray:
        """Preserve exact ns until subtraction, including at Unix epochs."""
        if type(origin_ns) is not int:
            raise ValueError("expected integer nanoseconds")
        return np.array([t - origin_ns for t in self.ns], dtype=float) * 1.0e-9

    def noise(
        self, independent_sd: np.ndarray, shared_sd: float, correlation_s: float
    ) -> np.ndarray:
        """Return within-trial noise covariance in squared measurement units.

        A stationary exponentially correlated component has SD shared_sd.
        It represents frame-to-frame noise only. Carry calibration and
        reference errors in the joint posterior across the complete study.
        """
        if independent_sd.shape != (len(self.ns),) or not np.all(
            np.isfinite(independent_sd) & (independent_sd > 0)
        ):
            raise ValueError("invalid white measurement noise")
        if not np.isfinite(shared_sd) or shared_sd < 0:
            raise ValueError("invalid colored measurement noise")
        elapsed = self.elapsed(self.ns[0])
        difference = np.abs(elapsed[:, None] - elapsed[None, :])
        return np.diag(independent_sd**2) + shared_sd**2 * decay(
            difference, correlation_s
        )


def decay(seconds: np.ndarray, correlation_s: float) -> np.ndarray:
    """Transition of a stationary unit-variance Ornstein-Uhlenbeck error.

    Its independent increment variance over each interval is 1 - decay².
    """
    if (
        not np.isfinite(correlation_s)
        or correlation_s <= 0
        or not np.all(np.isfinite(seconds) & (seconds >= 0))
    ):
        raise ValueError("invalid correlation interval")
    return np.exp(-seconds / correlation_s)
