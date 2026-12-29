# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline branch metrology. No driver, threshold or actuation dependencies."""

from dataclasses import dataclass
from math import isfinite
from math import sqrt


def decode_rms(code: int, range_a: float, fraction_bits: int) -> float:
    """Decode the upper half of 0x20 in A. Reject invalid legacy words."""
    if (
        not isinstance(code, int)
        or not 0 <= code <= 65535
        or fraction_bits not in (15, 16)
    ):
        raise ValueError("invalid IRMS field")
    if fraction_bits == 15 and code >= 32768:
        raise ValueError("negative signed Q15 indication")
    if not isfinite(range_a) or range_a <= 0:
        raise ValueError("invalid current range")
    # Nominal span multiplier, independent of residual installation gain
    return code * range_a * 1.19 / (1 << fraction_bits)


@dataclass(frozen=True)
class Feeder:
    """One shared gain, signed bias (A) and residual RMS (A) for a block."""

    gain: float
    offset_a: float
    noise_a: float

    def __post_init__(self) -> None:
        """Reject unsupported inputs before replay."""
        if (
            not all(map(isfinite, (self.gain, self.offset_a, self.noise_a)))
            or self.gain <= 0
            or self.noise_a < 0
        ):
            raise ValueError("invalid feeder calibration")

    def rms(self, mean_a: float, second_a2: float, cross_a2: float = 0.0) -> float:
        """Return nominal IRMS for one integration support.

        cross_a2 is E[(i-mean)*epsilon], with zero-mean residual epsilon.
        """
        if not all(map(isfinite, (mean_a, second_a2, cross_a2))):
            raise ValueError("nonfinite moment")
        var: float = second_a2 - mean_a**2
        if var < -1e-15 or cross_a2**2 > max(0.0, var) * self.noise_a**2 + 1e-20:
            raise ValueError("infeasible current/noise moments")
        sq: float = (
            (self.gain * mean_a + self.offset_a) ** 2
            + self.gain**2 * max(var, 0.0)
            + self.noise_a**2
            + 2 * self.gain * cross_a2
        )
        return sqrt(max(0.0, sq))

    def roots(self, rms_a: float, shape: float) -> tuple[float, ...]:
        """All branch RMS solutions given signed mean / RMS and zero cross term."""
        if not isfinite(shape) or abs(shape) > 1 or not isfinite(rms_a) or rms_a < 0:
            raise ValueError("invalid RMS or shape")
        a: float = self.offset_a * shape
        d: float = rms_a**2 - self.noise_a**2 - self.offset_a**2 + a * a
        if d < -1e-18:
            return ()
        h: float = sqrt(max(0.0, d))
        return tuple(
            sorted({max(0.0, x) / self.gain for x in (-a - h, -a + h) if x >= -1e-15})
        )

    def bounds(
        self, rms_a: float, filtered: bool = False
    ) -> tuple[float, float] | None:
        """Unsigned RMS range (A) or outer bounds on a mean of norms.

        Single raw windows assume zero current/noise covariance. For host
        averages assume the additive RMS is bounded in every contributing
        window. This gives no upper bound on an unseen individual peak.
        """
        if not isfinite(rms_a) or rms_a < 0:
            raise ValueError("invalid RMS")
        if filtered:
            budget: float = sqrt(self.offset_a**2 + self.noise_a**2)
            return max(0.0, rms_a - budget) / self.gain, (rms_a + budget) / self.gain
        if rms_a < self.noise_a:
            return None
        u: float = sqrt(rms_a**2 - self.noise_a**2)
        return (
            abs(u - abs(self.offset_a)) / self.gain,
            (u + abs(self.offset_a)) / self.gain,
        )


def window_moments(
    edges_ns: tuple[int, ...],
    amplitudes_a: tuple[float, ...],
    start_ns: int,
    end_ns: int,
) -> tuple[float, float]:
    """Integrate a piecewise constant branch waveform, never fill missing time."""
    if (
        not amplitudes_a
        or len(edges_ns) != len(amplitudes_a) + 1
        or not edges_ns[0] <= start_ns < end_ns <= edges_ns[-1]
    ):
        raise ValueError("uncovered integration interval")
    m: float = 0.0
    q: float = 0.0
    for i, a in enumerate(amplitudes_a):
        lo: int = edges_ns[i]
        hi: int = edges_ns[i + 1]
        if hi <= lo or not isfinite(a):
            raise ValueError("invalid waveform")
        weight: float = max(0, min(end_ns, hi) - max(start_ns, lo)) / (
            end_ns - start_ns
        )
        m += weight * a
        q += weight * a * a
    return m, q
