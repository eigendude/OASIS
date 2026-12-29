# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Compare paired offline pulse forecasts at a verified stationary epoch.

The caller supplies external support decisions and paired draws. The result
is a forecast comparison only. It cannot dispatch, commission or admit motion.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PulseDraw:
    """One joint realization, in the same signed coordinate throughout.

    Pair by (history, sample) across actions. History names denote distinct
    conditioning cases, not a mixture with assumed probabilities. Start and
    goal in m share a registration draw. Powered and coast travel in m are
    signed. Include failed pickup as a zero stroke. Recovery includes the
    option of remaining at rest inside the terminal tolerance.
    """

    history: str
    sample: int
    start_m: float
    goal_m: float
    powered_m: float
    coast_m: float
    recoverable: bool


@dataclass(frozen=True)
class PulseOption:
    """One externally screened signed count and issue-to-release plan in ns.

    Duration is the request. Draws include actual timing uncertainty.
    Support includes the initial position, full sweep and terminal envelope.
    """

    pwm: int
    request_ns: int
    supported: bool
    draws: tuple[PulseDraw, ...]


@dataclass(frozen=True)
class PulseScore:
    """Paired loss changes in m, worst across distinct histories.

    Gain compares against holding at the current start. Positive gain favors
    the candidate. Tail uses the upper fraction of absolute terminal errors.
    """

    pwm: int
    request_ns: int
    gain_m: float
    mean_error_m: float
    tail_error_m: float
    eligible: bool


@dataclass(frozen=True)
class Comparison:
    """No selected option means hold. Scores retain all screened options."""

    selected: PulseScore | None
    scores: tuple[PulseScore, ...]


def _risk(errors: list[float], fraction: float) -> tuple[float, float]:
    # Integrate the empirical upper tail, including a fractional boundary
    ordered: list[float] = sorted(errors, reverse=True)
    mass: float = len(errors) * fraction
    whole: int = int(mass)
    extra: float = (mass - whole) * ordered[whole] if whole < len(errors) else 0.0
    return math.fsum(errors) / len(errors), (math.fsum(ordered[:whole]) + extra) / mass


def compare(
    options: tuple[PulseOption, ...],
    *,
    tail_fraction: float,
    tail_weight: float,
    minimum_gain_m: float,
) -> Comparison:
    """Rank by guaranteed improvement in the specified empirical scenarios.

    Loss in m is the convex combination of mean and upper-tail absolute
    error. Require strict improvement over holding for every history, with
    no unsupported recovery. Equal scores favor shorter requests, then
    lower absolute demand. Recompute only from a new stationary observation.
    """
    if (
        not 0 < tail_fraction <= 1
        or not 0 <= tail_weight <= 1
        or not math.isfinite(minimum_gain_m)
        or minimum_gain_m < 0
    ):
        raise ValueError("Invalid loss parameters")
    keys: set[tuple[int, int]] = set()
    reference: dict[tuple[str, int], tuple[float, float]] | None = None
    scores: list[PulseScore] = []
    for option in options:
        key: tuple[int, int] = (option.pwm, option.request_ns)
        if (
            type(option.pwm) is not int
            or not 0 < abs(option.pwm) <= 255
            or type(option.request_ns) is not int
            or option.request_ns <= 0
            or type(option.supported) is not bool
            or not option.draws
            or key in keys
        ):
            raise ValueError("Invalid or duplicate pulse option")
        keys.add(key)
        starts: dict[tuple[str, int], tuple[float, float]] = {}
        baseline: dict[str, list[float]] = {}
        candidate: dict[str, list[float]] = {}
        eligible: bool = option.supported
        for row in option.draws:
            pair: tuple[str, int] = (row.history, row.sample)
            hold: float = row.start_m - row.goal_m
            end: float = hold + row.powered_m + row.coast_m
            if (
                not row.history
                or type(row.sample) is not int
                or row.sample < 0
                or type(row.recoverable) is not bool
                or pair in starts
                or not math.isfinite(hold)
                or not math.isfinite(end)
            ):
                raise ValueError("Invalid or duplicate joint draw")
            starts[pair] = row.start_m, row.goal_m
            baseline.setdefault(row.history, []).append(abs(hold))
            candidate.setdefault(row.history, []).append(abs(end))
            eligible = eligible and row.recoverable
        if reference is None:
            reference = starts
        elif reference != starts:
            raise ValueError("Different initial draws or incomplete pairing")
        gains: list[float] = []
        means: list[float] = []
        tails: list[float] = []
        for history, errors in candidate.items():
            mean, tail = _risk(errors, tail_fraction)
            old_mean, old_tail = _risk(baseline[history], tail_fraction)
            means.append(mean)
            tails.append(tail)
            gains.append(
                (1 - tail_weight) * (old_mean - mean) + tail_weight * (old_tail - tail)
            )
        gain: float = min(gains)
        scores.append(
            PulseScore(
                *key, gain, max(means), max(tails), eligible and gain > minimum_gain_m
            )
        )
    selected: PulseScore | None = min(
        (r for r in scores if r.eligible),
        key=lambda r: (-r.gain_m, r.request_ns, abs(r.pwm), r.pwm),
        default=None,
    )
    return Comparison(selected, tuple(scores))
