# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline bipolar reference contrasts for a motor feeder, in raw counts."""
from dataclasses import dataclass
from math import isfinite
from math import sqrt


@dataclass(frozen=True)
class Plateau:
    """Matched block averages, not an instantaneous pairing of registers."""

    signed_codes: float
    mean_square_rms_codes: float

    def __post_init__(self) -> None:
        """Reject missing and invalid blocks, preserving a true zero."""
        if (
            not isfinite(self.signed_codes)
            or not isfinite(self.mean_square_rms_codes)
            or self.mean_square_rms_codes < 0
        ):
            raise ValueError("invalid plateau")


@dataclass(frozen=True)
class Bipolar:
    """Common offset, signed gain bounds and RMS to signed scale ratio.

    Endpoints propagate a shared reference bound only. Estimate block
    scatter and between-session transfer separately. No calibration write.
    """

    offset_codes: float
    orientation: int
    sensitivity_per_a: float
    sensitivity_bounds: tuple[float, float]
    rms_to_signed: float
    signed_midpoint_error: float
    odd_energy_residual: float


def contrast(
    negative: Plateau,
    before: Plateau,
    positive: Plateau,
    after: Plateau,
    magnitude_a: float,
    reference_bound_a: float,
) -> Bipolar:
    """Equal and opposite DC plateaus with bracketing open records.

    Let S = b ± a I in signed counts, T² = k² E[S²] in RMS
    counts. The even energy contrast removes constant noise and bias
    energy. The signed span removes common offset. Their ratio cancels
    reference gain and current-sensor sensitivity. Test the unused odd
    energy contrast and midpoint to diagnose violations of symmetry.
    """
    if not (isfinite(magnitude_a) and 0 <= reference_bound_a < magnitude_a):
        raise ValueError("independent nonzero symmetric level required")
    b: float = (before.signed_codes + after.signed_codes) / 2
    delta: float = (positive.signed_codes - negative.signed_codes) / 2
    even: float = (
        positive.mean_square_rms_codes
        + negative.mean_square_rms_codes
        - before.mean_square_rms_codes
        - after.mean_square_rms_codes
    ) / 2
    if delta == 0 or even <= 0:
        raise ValueError("unresolved current contrast")
    k: float = sqrt(even) / abs(delta)
    return Bipolar(
        b,
        1 if delta > 0 else -1,
        abs(delta) / magnitude_a,
        (
            abs(delta) / (magnitude_a + reference_bound_a),
            abs(delta) / (magnitude_a - reference_bound_a),
        ),
        k,
        (positive.signed_codes + negative.signed_codes) / 2 - b,
        (positive.mean_square_rms_codes - negative.mean_square_rms_codes) / 2
        - 2 * k * k * b * delta,
    )


def trip_equivalent_a(
    indicated_a: float,
    signed_fraction: float,
    offset_a: float,
    residual_a: float,
    gain: float,
) -> float:
    """First outward crossing if zero is inside the indicated limit.

    This is a sensitivity at a specified signed mean/RMS fraction,
    not a physical trip limit or an inverse for a measured RMS.
    """
    if (
        not all(
            map(isfinite, (indicated_a, signed_fraction, offset_a, residual_a, gain))
        )
        or abs(signed_fraction) > 1
        or gain <= 0
        or residual_a < 0
        or indicated_a <= 0
    ):
        raise ValueError("invalid scenario")
    margin: float = indicated_a**2 - offset_a**2 - residual_a**2
    if margin <= 0:
        raise ValueError("no interior zero")
    b: float = offset_a * signed_fraction
    return (sqrt(b * b + margin) - b) / gain


@dataclass(frozen=True)
class Reversal:
    """Two slope estimates and two overidentifying energy checks."""

    signed_slopes_per_a: tuple[float, float]
    sensitivity_per_a: float
    orientation: int
    rms_to_signed: float
    energy_residuals: tuple[float, float]
    normalized_denominator_codes: float


def reversal(
    positive: Plateau,
    zero_positive: Plateau,
    negative: Plateau,
    zero_negative: Plateau,
    positive_a: float,
    negative_a: float,
) -> Reversal:
    """Unequal signed DC levels with a local interpolated zero per level.

    Let d be each signed shift in counts and D the change in mean IRMS
    square. Then D/d = k² (2 b + d) for stable central noise energy.
    Subtract polarities to remove the common offset. No meter reading
    enters k. Keep each residual to test offset and variance transfer.
    """
    if not (
        isfinite(positive_a) and isfinite(negative_a) and negative_a < 0 < positive_a
    ):
        raise ValueError("opposite signed reference currents required")
    dp: float = positive.signed_codes - zero_positive.signed_codes
    dn: float = negative.signed_codes - zero_negative.signed_codes
    if dp * dn >= 0:
        raise ValueError("no resolved reversal")
    ap: float = positive.mean_square_rms_codes - zero_positive.mean_square_rms_codes
    an: float = negative.mean_square_rms_codes - zero_negative.mean_square_rms_codes
    zp: float = 2 * zero_positive.signed_codes + dp
    zn: float = 2 * zero_negative.signed_codes + dn
    span: float = zp - zn
    if abs(span) < 1e-10 * max(abs(zp), abs(zn), 1.0):
        raise ValueError("singular reversal")
    ratio: float = (ap / dp - an / dn) / span
    if not isfinite(ratio) or ratio <= 0:
        raise ValueError("incompatible energy contrasts")
    return Reversal(
        (dp / positive_a, dn / negative_a),
        abs((dp - dn) / (positive_a - negative_a)),
        1 if dp > 0 else -1,
        sqrt(ratio),
        (ap - ratio * dp * zp, an - ratio * dn * zn),
        span,
    )
