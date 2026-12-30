# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Fixed-support residual diagnostics. A numerical pass never proves zero."""
from __future__ import annotations

from dataclasses import dataclass
from math import sqrt
from statistics import fmean
from statistics import median
from statistics import stdev

from oasis_control.measurement.feeder import decode_rms


NS: int = 1_000_000_000
# Commissioned 30 A board, signed Q15 and unsigned Q16 respectively
SIGNED_A: float = 35.7 / 32768
RMS_A: float = SIGNED_A / 2
# Divider ratio and ACS37800 voltage / active power full-scale factors
DIVIDER: float = 2008200 / 8200
RMS_V: float = 1.19 * 0.250 * DIVIDER / 65536
ACTIVE_W: float = 1.42 * 30 * 0.250 * DIVIDER / 32768
# Frozen assessment at nominal 30 Hz. These are data quality screens only.
SECONDS: int = 30
MIN_COUNT: int = 22
GAP_NS: int = 120_000_000
SCREEN_A: float = 0.005


def signed(word: int) -> int:
    """Signed low half of the original register."""
    return ((word & 65535) ^ 32768) - 32768


@dataclass(frozen=True)
class Sample:
    """One scan, one optional slot. Monotonic ns and literal register words.

    rms_ns dates the last RMS transfer. iv_ns dates the separate 2A slot.
    Equal RMS brackets allow a power comparison, never prove synchrony.
    """

    sequence: int
    mux: int
    rms_ns: int
    iv_ns: int
    end_ns: int
    before: int
    power: int
    after: int
    fault: int
    iv: int | None

    def check(self) -> None:
        """Reject failed hardware and malformed evidence before estimation."""
        fields: tuple[int, ...] = (self.before, self.power, self.after, self.fault)
        if self.iv is not None:
            fields += (self.iv,)
        if (
            any(type(w) is not int or not 0 <= w < 2**32 for w in fields)
            or any(
                type(n) is not int
                for n in (self.sequence, self.mux, self.rms_ns, self.iv_ns, self.end_ns)
            )
            or self.sequence <= 0
            or self.mux not in (1, 6)
            or not 0 < self.rms_ns <= self.iv_ns <= self.end_ns
            or (self.before | self.after) >> 31
            or self.fault & 6
        ):
            raise ValueError("Invalid feeder evidence or live/latched alarm")

    @property
    def amps(self) -> float | None:
        """Signed point in A inside the specified normalized range."""
        if self.iv is None or abs(signed(self.iv >> 16)) > 0.84 * 32768:
            return None
        return signed(self.iv >> 16) * SIGNED_A

    @property
    def rms(self) -> float:
        """Last independently readable Q16 IRMS in A, including tears."""
        return decode_rms(self.after >> 16, 30)

    @property
    def volts(self) -> float:
        """Voltage indication in V on the same word as rms."""
        return (self.after & 65535) * RMS_V

    @property
    def watts(self) -> float | None:
        """Indicated signed W. Preserve torn 21 but withhold the tuple."""
        return signed(self.power) * ACTIVE_W if self.before == self.after else None


@dataclass(frozen=True)
class Block:
    """Nonoverlapping duration and ordinary mean sensitivity in A."""

    seconds: int
    se_a: float
    low_a: float
    high_a: float


@dataclass(frozen=True)
class Assessment:
    """Assessment v1 in SI. The 10 s block affects effective n only."""

    start_ns: int
    signed_counts: tuple[int, ...]
    rms_counts: tuple[int, ...]
    means_a: tuple[float, ...]
    bias_a: float
    ordinary_a: float
    sd_a: float
    effective_n: float
    blocks: tuple[Block, ...]
    distance_a: float
    half_shift_a: float
    clips: int
    open_square_a2: float
    noise_rms_a: float | None
    rejected: tuple[str, ...]


def assess(rows: tuple[Sample, ...], start_ns: int) -> Assessment:
    """Assess one complete open candidate. Never slide to rescue a failure."""
    if (
        type(start_ns) is not int
        or start_ns <= 0
        or not rows
        or len(rows) > SECONDS * 30
    ):
        raise ValueError("Invalid fixed assessment support")
    end: int = start_ns + SECONDS * NS
    x: list[list[int]] = [[] for _ in range(SECONDS)]
    y: list[list[float]] = [[] for _ in range(SECONDS)]
    last: int = start_ns
    prev: Sample | None = None
    for row in rows:
        row.check()
        if prev is not None and (
            row.mux != prev.mux
            or row.sequence != prev.sequence + 1
            or row.rms_ns <= prev.end_ns
        ):
            raise ValueError("Discontinuous, overlapping or mixed scans")
        prev = row
        if not start_ns <= row.rms_ns < end or row.end_ns > end:
            raise ValueError("Outside assessment support")
        y[(row.rms_ns - start_ns) // NS].append(row.rms)
        if row.iv is not None:
            if (
                row.amps is None
                or not last < row.iv_ns < end
                or row.iv_ns - last > GAP_NS
            ):
                raise ValueError("Invalid signed slot or gap")
            x[(row.iv_ns - start_ns) // NS].append(signed(row.iv >> 16))
            last = row.iv_ns
    if end - last > GAP_NS or min(min(map(len, x)), min(map(len, y))) < MIN_COUNT:
        raise ValueError("Incomplete per-second support or endpoint gap")

    # Work in signed counts until clipping is decided, preserving exact ties
    means: list[float] = [fmean(v) for v in x]
    center: float = median(means)
    limit: float = 3 * 1.4826 * median(abs(v - center) for v in means)
    clips: int = sum(abs(v - center) > limit for v in means)
    bias: float = fmean(min(center + limit, max(center - limit, v)) for v in means)
    flat: list[int] = [i for b in x for i in b]
    sd: float = stdev(flat)
    blocks: list[Block] = []
    distance: float = 0
    # Two-sided approximate 95% t factors for 30, 10, 6 and 3 blocks.
    # The frozen v1 table caps degrees of freedom at 11 for 1 s blocks.
    for seconds, mult in ((1, 2.201), (3, 2.262), (5, 2.571), (10, 4.303)):
        values: list[float] = [
            fmean(means[i : i + seconds]) for i in range(0, SECONDS, seconds)
        ]
        se: float = stdev(values) / sqrt(len(values))
        high: float = fmean(values) + mult * se
        low: float = fmean(values) - mult * se
        blocks.append(Block(seconds, se * SIGNED_A, low * SIGNED_A, high * SIGNED_A))
        if seconds < 10:
            distance = max(distance, abs(high - bias), abs(low - bias))
    scale: float = max(sd * SIGNED_A / sqrt(len(flat)), *(b.se_a for b in blocks))
    shift: float = (fmean(means[15:]) - fmean(means[:15])) * SIGNED_A
    second: float = fmean(v * v for b in y for v in b)
    noise: float = second - (bias * SIGNED_A) ** 2
    reasons: list[str] = []
    if limit == 0:
        reasons.append("degenerate" if clips else "constant bins")
    if clips:
        reasons.append("clipped")
    if distance * SIGNED_A > SCREEN_A:
        reasons.append("uncertainty")
    if abs(shift) > SCREEN_A:
        reasons.append("drift")
    if noise < 0 or len({v for b in y for v in b}) < 2:
        reasons.append("unsupported noise floor")
    return Assessment(
        start_ns,
        tuple(map(len, x)),
        tuple(map(len, y)),
        tuple(v * SIGNED_A for v in means),
        bias * SIGNED_A,
        fmean(flat) * SIGNED_A,
        sd * SIGNED_A,
        min(len(flat), (sd * SIGNED_A / scale) ** 2) if scale else 0,
        tuple(blocks),
        distance * SIGNED_A,
        shift,
        clips,
        second,
        sqrt(noise) if noise >= 0 else None,
        tuple(reasons),
    )
