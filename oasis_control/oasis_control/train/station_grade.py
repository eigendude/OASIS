# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Motor 01 on periodic nominal T0 chainage. No image or array dependencies."""

from __future__ import annotations

import json
import math
from bisect import bisect_right
from hashlib import sha256
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train.track import JOINTS
from oasis_control.train.track import PIECES


_RAW: bytes = Path(__file__).with_name("rail.json").read_bytes()
DIGEST: str = sha256(_RAW).hexdigest()
_DATA: Row = json.loads(_RAW)
SURVEY: str = _DATA["survey"]
TURN: tuple[float, ...] = tuple(_DATA["turn_rad"])
S: tuple[float, ...] = tuple(s / 1000 for s in _DATA["s_mm"])
XYZ: tuple[tuple[float, ...], ...] = tuple(
    tuple(v / 1000 for v in p) for p in _DATA["xyz_mm"]
)
D: list[list[float]] = _DATA["derivative"]
Z: tuple[float, ...] = tuple(p[2] for p in XYZ)
CONTACTS: tuple[float, ...] = tuple(x / 1000 for x in _DATA["wheels_mm"])
CHORD: float = 0.160
EQUAL: tuple[float, ...] = (0.25,) * 4
G: float = 9.80665
if (
    _DATA["schema"] != "oasis.rail/1"
    or len(S) != len(JOINTS)
    or XYZ[0] != XYZ[-1]
    or any(abs(a * 1000 - b) > 1e-8 for a, b in zip(S, JOINTS))
):
    raise ValueError("Incompatible controller rail survey")


def grade(i: int) -> float:
    """Outgoing rise per nominal arc length at joint i."""
    return (Z[i + 1] - Z[i]) / (S[i + 1] - S[i])


def level_straight(anchor: int) -> tuple[float, float]:
    """Contiguous level straight through the reference joint, in metres."""
    lo: int = anchor
    hi: int = anchor
    while lo > 0 and PIECES[lo - 1] == "S" and abs(grade(lo - 1)) < 1e-12:
        lo -= 1
    while hi < len(PIECES) and PIECES[hi] == "S" and abs(grade(hi)) < 1e-12:
        hi += 1
    return S[lo], S[hi]


def _segment(s: float) -> tuple[int, float, float]:
    if not math.isfinite(s):
        raise ValueError("Invalid chainage")
    u: float = s % S[-1]
    # Resolve roundoff in subtraction of wheel offsets at a knot
    i: int = bisect_right(S, u + 1e-12) - 1
    if i == len(S) - 1:
        i, u = 0, 0.0
    span: float = S[i + 1] - S[i]
    return i, span, max(0.0, u - S[i]) / span


def piece(s: float) -> int:
    """Index of the outgoing piece on the current winding."""
    return _segment(s)[0]


def surface(s: float) -> tuple[float, float]:
    """Height in metres and outgoing rise/run."""
    i, _, t = _segment(s)
    return Z[i] + t * (Z[i + 1] - Z[i]), grade(i)


def contact(s: float) -> tuple[float, float, float]:
    """Track.contacts in metres, using the same periodic Hermite knots."""
    i, h, t = _segment(s)
    a: tuple[float, ...] = XYZ[i]
    b: tuple[float, ...] = XYZ[i + 1]

    def axis(k: int) -> float:
        return (
            a[k]
            + (b[k] - a[k]) * t
            + t
            * (1 - t)
            * ((1 - 2 * t) * (a[k] - b[k]) + h * ((1 - t) * D[i][k] - t * D[i + 1][k]))
        )

    return axis(0), axis(1), a[2] + t * (b[2] - a[2])


def geometry(rear: float, shares: tuple[float, ...] = EQUAL) -> Row:
    """Static share hypotheses are independent of the 160 mm tracking chord."""
    if not (
        len(shares) == len(CONTACTS)
        and all(0 <= w <= 1 for w in shares)
        and abs(sum(shares) - 1) < 1e-12
    ):
        raise ValueError("Invalid load shares")
    s: list[float] = [rear + offset for offset in CONTACTS]
    samples: list[tuple[float, float]] = [surface(x) for x in s]
    z: list[float] = [q[0] for q in samples]
    grades: list[float] = [q[1] for q in samples]
    slope: list[float] = [a / math.hypot(1, a) for a in grades]
    start: tuple[float, float, float] = contact(rear)
    span: float = CHORD
    front: tuple[float, float, float] = start
    for _ in range(3):
        front = contact(rear + span)
        span *= CHORD / math.dist(start, front)
    proxy: float = (z[-1] - z[0]) / CONTACTS[-1]
    return {
        "s_m": s,
        "z_m": z,
        "grade": grades,
        "load_assumption": shares,
        "contact_pitch_rad": math.atan(proxy),
        "chord_pitch_rad": math.atan2(
            front[2] - start[2], math.dist(start[:2], front[:2])
        ),
        "contact_residual_m": [
            v - z[0] - offset * proxy for offset, v in zip(CONTACTS, z)
        ],
        "gravity_m_s2": -G * sum(w * g for w, g in zip(shares, slope)),
        "load_extremes_m_s2": [-G * max(slope), -G * min(slope)],
        "potential_proxy_J_kg": G * sum(w * h for w, h in zip(shares, z)),
    }


def crossings(start: float, end: float) -> list[Row]:
    """Unwrapped breakpoints for every wheel, including J78/J0 once."""
    lo, hi = sorted((start, end))
    events: list[Row] = []
    for wheel, o in enumerate(CONTACTS):
        for lap in range(
            math.floor((lo + o) / S[-1]) - 1, math.floor((hi + o) / S[-1]) + 2
        ):
            for j, knot in enumerate(S[:-1]):
                x: float = round(knot + lap * S[-1] - o, 12)
                if lo <= x <= hi:
                    events.append(
                        {
                            "rear_m": x,
                            "wheel": wheel,
                            "joint": j,
                            "incoming_grade": grade((j - 1) % len(PIECES)),
                            "outgoing_grade": grade(j),
                        }
                    )
    return sorted(events, key=lambda r: r["rear_m"], reverse=end < start)


def preview(rear: float, alternative: float) -> Row:
    """Both stripe constructions. Their spread is not a displacement bound."""
    return {
        "survey": SURVEY,
        "legacy": geometry(rear),
        "print": geometry(alternative),
        "qualification": "Nominal contacts, equal shares, no inertia correction. Registration and support errors unresolved.",
        "grade_stopping_bound_m": None,
        "rollback_bound_m": None,
        "repeatable": False,
    }
