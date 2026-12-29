################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded, source-ordered evidence from Station sensors."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic
from typing import TypeVar

from oasis_control.measurement.uno import RailUncertainty


T = TypeVar("T")

# At 15 Hz allow two missing exposures before breaking correspondence
FRAME_GAP: float = 3 / 15

# Stationary admission only. Never use this as a stream gap, stop
# deadline, in-motion limit, or post-withdrawal rest allowance.
ADMISSION_NS: int = 225_000_000


def admission_age(source: object, now: int) -> bool:
    return (
        type(source) is int
        and type(now) is int
        and 0 < source <= now <= source + ADMISSION_NS
    )


NOISE_MM: float = 2.0


@dataclass(frozen=True)
class Sample(Generic[T]):
    """All times in seconds on one local timeline. None done means queued."""

    source: float
    received: float
    done: float | None
    value: T


@dataclass(frozen=True)
class View:
    """Registered rear position, mm right of print center. None means unseen."""

    rear: float | None
    clear: bool | None
    # Raw image column of a measured trailing feature, never a rear fix
    exit_px: int | None = None


@dataclass(frozen=True)
class Rail:
    """Independently known count or None, and measured signed rail volts."""

    count: int | None
    volts: float

    # Signed programmed duty and complete source record, independent of pins
    programmed: int | None = None
    supply_v: float | None = None
    snapshot: tuple[int, ...] = ()
    uncertainty: RailUncertainty | None = None
    # Leave-one-out sensitivity (V) of an exact ADC join. Absent in
    # archived records scored before this check was introduced.
    influence_v: float | None = None

    # Active tap volts per code. Unavailable in historical traces
    code_v: float | None = None


@dataclass(frozen=True)
class Feed:
    """Stamp-matched Station and far RMS amperes and any hardware alarm."""

    station: float
    far: float
    alarm: bool = False
    # Filtered ACS37800 diagnostics. Reverse active power can read zero
    # under load. Neither power nor meter voltage qualifies movement
    station_w: float | None = None
    far_w: float | None = None
    station_v: float | None = None
    far_v: float | None = None
