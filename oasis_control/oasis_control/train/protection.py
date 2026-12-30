# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Independent feeder and aggregate guards. Limits belong to the installation."""

from __future__ import annotations

from collections import deque
from math import isfinite

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row


# Convert configured support seconds to integer source clock units
NS: int = 10**9
# Motor 01 indication ceiling. Branch and rolling guards act independently.
MAX_INDICATED_A: float = 0.175


def meter_values(row: Row) -> list[float]:
    """Reject unversioned feeder evidence before using positional SI fields."""
    if row.get("irms") != IRMS:
        raise ValueError("Incompatible IRMS evidence")
    return row["values"]


def check_branch(
    index: int, reading: tuple[float, float, float, bool], stops: Row
) -> None:
    if stops.get("irms") != IRMS or not 0 < stops["branch_a"] <= MAX_INDICATED_A:
        raise ValueError("Incompatible IRMS branch stop")
    volts, amps, watts, ok = reading
    channel: str = f"Feeder {index % 4} {'raw' if index >= 4 else 'filtered'}"
    if not ok or not all(map(isfinite, reading[:3])) or min(volts, amps) < 0:
        raise ValueError(f"{channel} alarm or invalid measurement {reading}")
    if amps >= stops["branch_a"] or volts > stops["branch_v"]:
        raise ValueError(
            f"{channel} study stop {amps} A RMS, {volts} V RMS. Require < {stops['branch_a']} A and <= {stops['branch_v']} V"
        )


class ElectricalWindow:
    """Raw scan ns, sum of indicated RMS A and signed W across all steps."""

    def __init__(self, policy: Row) -> None:
        if policy.get("irms") != IRMS or not 0 < policy["sum_a"] <= MAX_INDICATED_A:
            raise ValueError("Incompatible IRMS aggregate policy")
        self.policy: Row = policy.copy()
        self.power: deque[tuple[int, float, float]] = deque()

    def observe(self, stamp: int, values: list[float]) -> None:
        # Use both channels of each raw pair once, across all transitions
        p: Row = self.policy
        if len(values) < 6 or not all(map(isfinite, values[2:6])):
            raise ValueError("Invalid raw meter pair")
        if self.power and stamp <= self.power[-1][0]:
            raise ValueError("Meter order")
        self.power.append((stamp, values[2] + values[3], values[4] + values[5]))
        while self.power[0][0] < stamp - p["power_s"] * NS:
            self.power.popleft()
        n: int = p["current_pairs"]
        if (
            len(self.power) >= n
            and sum(v[1] for v in list(self.power)[-n:]) / n >= p["sum_a"]
        ):
            raise ValueError("Sustained current")
        if (
            stamp - self.power[0][0] >= p["support_s"] * NS
            and sum(v[2] for v in self.power) / len(self.power) < p["sum_w"]
        ):
            raise ValueError("Sustained signed power")
