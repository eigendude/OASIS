# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bound a single forward approach to an unwrapped T0 window."""

from __future__ import annotations

from math import remainder
from math import sqrt

from oasis_control.measurement.support import Row
from oasis_control.train import regulation
from oasis_control.train.trajectory import integer


def encode(spec: Row) -> str:
    """Encode millimetres and mm/s separately from the immutable visits."""
    if set(spec) != {
        "origin_mm",
        "travel_mm",
        "half_mm",
        "speed_mm_s",
        "tolerance_mm_s",
        "cut",
    }:
        raise ValueError("Incomplete T0 entry conditions")
    start: int = integer(spec["origin_mm"], 0, int(regulation.CIRCUIT * 1000))
    travel: int = integer(spec["travel_mm"], 0, int(regulation.CIRCUIT * 1000))
    half: int = integer(spec["half_mm"], 0, 1000)
    speed: int = integer(spec["speed_mm_s"], 0, 500)
    tol: int = integer(spec["tolerance_mm_s"], 0, 120)
    cut: int = integer(spec["cut"], 0, 1)
    if travel:
        if speed not in (*regulation.PILOTS, *regulation.COMMISSIONED) or not (
            0 < half < travel and tol
        ):
            raise ValueError("Unsupported forward entry")
    elif half or speed or tol or cut:
        raise ValueError("Standing start requires a zero entry")
    return "g" + "".join(f"{x:04x}" for x in (start, travel, half, speed, tol, cut))


def decode(key: str) -> Row:
    result: Row = dict(
        zip(
            (
                "origin_mm",
                "travel_mm",
                "half_mm",
                "speed_mm_s",
                "tolerance_mm_s",
                "cut",
            ),
            (int(key[i : i + 4], 16) for i in range(1, 25, 4)),
        )
    )
    if encode(result) != key:
        raise ValueError("Noncanonical T0 entry")
    return result


def assess(spec: Row, direct: Row, advice: Row, start: Row, now: int) -> Row:
    """Project from query once. A missed gate terminates without excitation."""
    target: float = (spec["origin_mm"] + spec["travel_mm"]) / 1000
    half: float = spec["half_mm"] / 1000
    x: float = direct["rear_m"]
    if x >= target + half:
        return {"action": "skip", "reason": "passed window", "target_m": target}
    if not advice["valid"]:
        return {"action": "approach", "reason": advice["state"], "target_m": target}
    projected: float = x + remainder(advice["predicted_rear_m"] - x, regulation.CIRCUIT)
    v: float = advice["predicted"]
    ss, _, vv = advice["prediction_covariance"]
    # Two conditional scales plus common registration and one dispatch
    # interval of timing sensitivity. A design screen, not a hard bound
    radius: float = (
        2 * sqrt(ss) + max(start["allowance_m"], direct["shared_m"]) + 0.1 * abs(v)
    )
    spread: float = 2 * sqrt(vv) + advice["parameter_sigma_m_s"]
    result: Row = {
        "action": "approach",
        "target_m": target,
        "predicted_m": projected,
        "predicted_m_s": v,
        "radius_m": radius,
        "spread_m_s": spread,
        "application_ns": advice["application_ns"],
    }
    if projected > target + half:
        result.update(action="skip", reason="predicted overshoot")
    elif abs(projected - target) + radius > half:
        result.update(reason="position or uncertainty")
    elif abs(v - spec["speed_mm_s"] / 1000) + spread > spec["tolerance_mm_s"] / 1000:
        result.update(reason="entry velocity or uncertainty")
    elif (
        len(direct["cameras"]) < 2
        or not 0 <= now - direct["last_progress_ns"] <= regulation.FRESH
    ):
        result.update(reason="insufficient direct support")
    elif now - advice["confirmed_ns"] < regulation.DWELL_NS:
        result.update(reason="minimum confirmed dwell")
    else:
        result.update(action="cut" if spec["cut"] else "excite")
    return result
