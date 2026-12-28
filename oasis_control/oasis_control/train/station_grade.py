# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Motor 01 on the surveyed Station straight. SI units and nominal T0 chainage."""

from __future__ import annotations

import math

from oasis_control.measurement.support import Row


# Registered contact_centers[:6], including the outgoing grade at J4.
SURVEY = "bb1c92f5d2411e35483aaaef3dfbe7ede386767ee49f06edb1416b1c3c04a326"
Z = (0.0128, 0.0192, 0.0192, 0.0128, 0.0096, 0.0096)
STEP = 0.128
CONTACTS = (0.0, 0.048, 0.124, 0.148)
CHORD = 0.160
EQUAL = (0.25,) * 4
G = 9.80665


def surface(s: float) -> tuple[float, float]:
    """Height and outgoing rise/run, resolving roundoff at nominal joints."""
    if not 0 <= s < 5 * STEP:
        raise ValueError("Outside Station survey")
    i = min(4, math.floor(round(s / STEP, 12)))
    slope = (Z[i + 1] - Z[i]) / STEP
    return Z[i] + slope * (s - i * STEP), slope


def geometry(rear: float, shares: tuple[float, ...] = EQUAL) -> Row:
    """Load hypotheses stay separate from the 160 mm tracking chord."""
    if not (
        len(shares) == 4
        and all(0 <= w <= 1 for w in shares)
        and abs(sum(shares) - 1) < 1e-12
    ):
        raise ValueError("Invalid load shares")
    s = [rear + offset for offset in CONTACTS]
    samples = [surface(x) for x in s]
    z = [q[0] for q in samples]
    grades = [q[1] for q in samples]
    slope = [a / math.hypot(1, a) for a in grades]
    # The tracking chord spans a sloped straight. Mechanical pitch is
    # sensitive to which supports carry load and to suspension compliance.
    span = CHORD
    for _ in range(3):
        rise = surface(rear + span)[0] - z[0]
        span = math.sqrt(CHORD**2 - rise**2)
    proxy = (z[-1] - z[0]) / CONTACTS[-1]
    return {
        "s_m": s,
        "z_m": z,
        "grade": grades,
        "load_assumption": shares,
        "contact_pitch_rad": math.atan(proxy),
        "chord_pitch_rad": math.atan2(rise, span),
        "contact_residual_m": [
            v - z[0] - offset * proxy for offset, v in zip(CONTACTS, z)
        ],
        "gravity_m_s2": -G * sum(w * g for w, g in zip(shares, slope)),
        "load_extremes_m_s2": [-G * max(slope), -G * min(slope)],
        "potential_proxy_J_kg": G * sum(w * h for w, h in zip(shares, z)),
    }


def crossings(start: float, end: float) -> list[Row]:
    """Break the path at *every* wheel crossing, retaining both slope limits."""
    surface(min(start, end))
    surface(max(start, end) + CHORD)
    events = []
    for wheel, o in enumerate(CONTACTS):
        for joint in range(1, 5):
            x = round(STEP * joint - o, 12)
            if min(start, end) <= x <= max(start, end):
                events.append(dict_from_joint(wheel, joint, x))
    return sorted(events, key=lambda r: r["rear_m"], reverse=end < start)


def dict_from_joint(wheel: int, joint: int, x: float) -> Row:
    return {
        "rear_m": x,
        "wheel": wheel,
        "joint": joint,
        "incoming_grade": (Z[joint] - Z[joint - 1]) / STEP,
        "outgoing_grade": (Z[joint + 1] - Z[joint]) / STEP,
    }


def preview(rear: float, alternative: float) -> Row:
    """Report both stripe constructions without treating their spread as a bound."""
    primary = geometry(rear)
    other = geometry(alternative)
    return {
        "survey": SURVEY,
        "legacy": primary,
        "print": other,
        "qualification": "Contact estimates, equal shares, no inertia correction. Neither registration is a displacement bound.",
        "grade_stopping_bound_m": None,
        "rollback_bound_m": None,
        "repeatable": False,
    }
