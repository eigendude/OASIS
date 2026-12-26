################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Application bracket sensitivity and optional explicit rail response."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.velocity.observer import Interval
from oasis_control.train.velocity.observer import Unsupported


@dataclass(frozen=True)
class Edge:
    """Confirmed transition bracket and receipt in joined integer ns."""

    lower: int
    upper: int
    received: int
    actual: Input


def timeline(
    start: int,
    now: int,
    initial: Input,
    changes: tuple[Edge, ...],
    *,
    fraction: float = 0.5,
) -> tuple[Interval, ...]:
    """Use one coherent point in each supported application bracket.

    Initial is the confirmed level before any supplied edges. Replay
    endpoints separately for sensitivity. A future receipt cannot
    establish history and no dispatch delay is added here.
    """
    if not 0 <= fraction <= 1 or start > now or len(changes) > 255:
        raise Unsupported("invalid history")
    out: list[Interval] = []
    cursor: int = start
    value: Input = initial
    previous: int | None = None
    for edge in changes:
        if not (
            edge.lower <= edge.upper <= edge.received <= now
            and (previous is None or previous <= edge.lower)
        ):
            raise Unsupported("unconfirmed or overlapping edge")
        previous = edge.upper
        stamp: int = edge.lower + round(fraction * (edge.upper - edge.lower))
        if stamp > cursor:
            out.append(Interval(cursor, stamp, value))
            cursor = stamp
        value = edge.actual
    if now > cursor:
        out.append(Interval(cursor, now, value))
    return tuple(out)


def rail_mean(
    command: Input,
    full_v: float,
    *,
    initial_v: float,
    duration_s: float,
    tau_s: float | None,
    explicit: bool,
) -> Input:
    """Optional first-order voltage step for a declared external circuit.

    Measured interval means and effective fits bypass the filter. Supply
    initial voltage at this interval's start, never an earlier request.
    """
    if command.volts is not None:
        return command
    if not explicit:
        if tau_s is not None:
            raise Unsupported("unresolved or embedded electrical response")
        return command
    if not (
        tau_s is not None
        and 0 < tau_s < math.inf
        and 0 < duration_s < math.inf
        and 0 <= initial_v < math.inf
        and 0 < full_v < math.inf
        and command.pwm
    ):
        raise Unsupported("missing powered electrical support")
    # Average of exp(-t/tau) over the interval
    ratio: float = duration_s / tau_s
    weight: float = -math.expm1(-ratio) / ratio
    final: float = full_v * command.pwm / 255
    return Input(command.pwm, final + (initial_v - final) * weight, command.pickup)
