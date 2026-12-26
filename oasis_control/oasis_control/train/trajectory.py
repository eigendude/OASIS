# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Finite forward setpoints. No access to hardware, clocks or files."""

from __future__ import annotations

import math
import re
import struct
from random import Random

from oasis_control.measurement.support import Row
from oasis_control.train.experiment import DISPATCH


# Unsigned count, minimum dwell in ms and optional Station rear plane in mm
Point = tuple[int, int, int]
# Same event capacity as the owner's route, including automatic visits
CAPACITY: int = 60
# Keep more than one lease between deadlines even with one late decision
MIN_MS: int = 400


def integer(x: object, low: int, high: int) -> int:
    if type(x) is not int or not low <= x <= high:
        raise ValueError(f"Expected integer in [{low}, {high}]")
    return x


def validate(point: Point) -> Point:
    pwm, ms, plane = point
    integer(pwm, 63, 118)
    integer(ms, MIN_MS, 65535)
    if plane:
        # Stay near the reviewed 40 mm bracket inside the approach view
        integer(plane, 25, 65)
    return point


def expand(spec: Row) -> tuple[int, str, list[Point]]:
    """Compile JSON to exact visits. A repeated count never pulses the rail."""
    if not isinstance(spec, dict) or set(spec) != {"seed", "end", "steps"}:
        raise ValueError("Expected seed, end and steps")
    seed: int = integer(spec["seed"], 0, 2**32 - 1)
    rng: Random = Random(seed)
    steps: list[Row] = spec["steps"]
    if (
        spec["end"] not in ("coast", "park")
        or not isinstance(steps, list)
        or not 1 <= len(steps) <= CAPACITY
    ):
        raise ValueError("Expected finite steps ending in coast or park")
    result: list[Point] = []
    for row in steps:
        if not isinstance(row, dict):
            raise ValueError("Invalid step")
        op: str = row.get("op", "")
        ms: int = integer(row.get("ms"), MIN_MS, 65535)
        plane: int = integer(row.get("until_mm", 0), 0, 65)
        fields: set[str] = set(row) - {"op", "ms", "until_mm"}
        counts: list[int]
        if op in ("hold", "step") and fields == {"pwm"}:
            counts = [row["pwm"]]
        elif op == "ramp" and fields == {"to", "n"} and result:
            start: int = result[-1][0]
            end: int = integer(row["to"], 63, 118)
            n: int = integer(row["n"], 1, CAPACITY)
            counts = [start + round((end - start) * i / n) for i in range(1, n + 1)]
        elif op in ("stairs", "prbs", "random"):
            levels: list[int] = row.get("levels", [])
            if not isinstance(levels, list) or not 1 <= len(levels) <= CAPACITY:
                raise ValueError("Missing levels")
            for level in levels:
                integer(level, 63, 118)
            if op == "stairs" and fields == {"levels"}:
                counts = levels
            elif op != "stairs" and fields == {"levels", "n"}:
                n = integer(row["n"], 1, CAPACITY)
                if len(set(levels)) != len(levels) or (
                    len(levels) != 2 if op == "prbs" else len(levels) < 3
                ):
                    raise ValueError("Expected distinct excitation levels")
                counts = [rng.choice(levels) for _ in range(n)]
            else:
                raise ValueError("Invalid sequence fields")
        else:
            raise ValueError("Invalid setpoint or missing ramp origin")
        for count in counts:
            result.append(validate((count, ms, plane)))
        if len(result) > CAPACITY:
            raise ValueError("Too many visits")
    return seed, spec["end"], result


def encode(spec: Row) -> str:
    seed, finish, points = expand(spec)
    # Bind the expanded sequence, including random draws, into the ticket
    return struct.pack(">IB", seed, int(finish == "coast")).hex() + "".join(
        struct.pack(">BHB", *p).hex() for p in points
    )


def decode(data: str) -> tuple[int, str, list[Point]]:
    if not re.fullmatch(r"[a-f0-9]{8}0[01](?:[a-f0-9]{8}){1,60}", data):
        raise ValueError("Invalid program key")
    return (
        int(data[:8], 16),
        "coast" if data[9] == "1" else "park",
        [
            validate((p, ms, x))
            for p, ms, x in struct.iter_unpack(">BHB", bytes.fromhex(data[10:]))
        ],
    )


class Schedule:
    """One local steady clock. Position waits start a new timed interval."""

    def __init__(self) -> None:
        self.last: int = 0
        self.due: int = 0
        self.waiting: bool = False

    def enter(self, stamp: int, ms: int) -> None:
        self.due = (stamp if self.waiting or not self.due else self.due) + ms * 10**6
        self.waiting = False

    def ready(self, stamp: int, confirmed: bool, gate: bool, hit: bool) -> bool:
        if stamp <= self.last or not self.due:
            raise ValueError("Invalid monotonic clock")
        self.last = stamp
        if stamp < self.due:
            return False
        if not confirmed or (
            not self.waiting and stamp - self.due >= math.ceil(DISPATCH * 1e9)
        ):
            raise ValueError("Unconfirmed or late program transition")
        self.waiting = gate
        return not gate or hit
