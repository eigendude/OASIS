################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Motor-specific cruise identification and per-interval pace control."""

from __future__ import annotations

import argparse
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path


MIN_MV = 2420
REFERENCE_MV = 2550
# Starting cruise and rolling exploration have different admission rules.
MAX_MV = 2850


def rolling_mv(count: int) -> int:
    """Center the request within a bridge count, below nominal, without boost."""
    from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE
    from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT

    mv = round((count + 0.5) * 1000 / (1023 * MOTOR_DUTY_CYCLE_PER_VOLT))
    if type(count) is not int or count < 60 or mv > 1000 * NOMINAL_MOTOR_VOLTAGE:
        raise ValueError("Outside nominal rolling range")
    return mv


def rolling_setting(mv: int) -> bool:
    from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT

    if mv in (2890, 2935, 2980):
        return True
    if mv < 3000 or mv > 7300:
        return False
    return mv == rolling_mv(int(mv * MOTOR_DUTY_CYCLE_PER_VOLT * 1.023))


def transit_bound(v: float) -> float:
    """Increase the clearance reserve with drive beyond the L87 baseline."""
    return 500.0 * max(1.0, v / 2.83)


def transfer_seconds(v: float) -> float:
    # 1920 mm half-straight. Reserve three watchdog periods for exit,
    # dispatch and expiry and 300 ms for observed runout, rounded up.
    return min(2.0, 1920.0 / transit_bound(v) - 1.05)


CONSIST = "rebuilt reference boxcar"


@dataclass(frozen=True)
class Pace:
    """Wire values are millivolts and thousandths of a lap/minute."""

    motor: str
    target: int
    low: int
    high: int
    slow: int
    fast: int
    steps: tuple[int, ...] = ()

    def __post_init__(self) -> None:
        """Admit calibration points or an interpolated in-range target."""
        if not re.fullmatch("[0-9]{2}", self.motor) or self.motor == "00":
            raise ValueError("Use a two-digit motor identity")
        if any(
            type(n) is not int
            for n in (self.low, self.high, self.target, self.slow, self.fast)
        ):
            raise ValueError("Invalid pace units")

        def permitted(mv: int) -> bool:
            return MIN_MV <= mv <= MAX_MV or (
                self.motor == "01" and not self.target and rolling_setting(mv)
            )

        if not (self.low <= self.high and permitted(self.low) and permitted(self.high)):
            raise ValueError("Outside the qualified cruise range")
        if (
            not isinstance(self.steps, tuple)
            or len(self.steps) > 2
            or any(type(mv) is not int or not permitted(mv) for mv in self.steps)
        ):
            raise ValueError("Invalid calibration settings")
        if self.steps and self.target:
            raise ValueError("Cannot mix pace feedback and calibration")
        if self.target == 0 and self.low == self.high and self.slow == self.fast == 0:
            return
        if not (
            self.low < self.high
            and 750 <= self.slow <= self.target <= self.fast <= 1600
            and self.fast - self.slow >= 30
        ):
            raise ValueError(
                "Request outside measured range or unresolved speed response"
            )

    def validate_returns(self, returns: int) -> None:
        if self.initial > MAX_MV:
            raise ValueError("New speeds require a witnessed rolling transfer")
        for before, after in zip((self.initial, *self.steps), self.steps):
            if after > MAX_MV and before < 2830:
                raise ValueError("Establish PWM 59 before testing a higher speed")
            if after > 3000 and (
                after - before > 500 or transfer_seconds(after / 1000) < 1.5
            ):
                raise ValueError("Insufficient straight for ramp and rail verification")
        if self.steps and returns != 2 * (1 + len(self.steps)):
            raise ValueError("Need one transition between calibrated intervals")
        if not 1 <= returns <= 6 or (self.target and returns < 2):
            raise ValueError("Pace feedback requires a flying interval")

    @property
    def elevated_wire(self) -> str:
        return self.wire if self.steps and max(self.steps) > 3000 else ""

    @property
    def wire(self) -> str:
        return (
            f"{self.motor}-{self.target}-{self.low}-{self.high}-{self.slow}-{self.fast}"
            + "".join(f"-{mv}" for mv in self.steps)
        )

    @classmethod
    def parse(cls, text: str) -> Pace:
        parts = text.split("-")
        if not 6 <= len(parts) <= 8:
            raise ValueError("Missing pace plan")
        motor, a, b, c, d, e, *steps = parts
        result = cls(
            motor, int(a), int(b), int(c), int(d), int(e), tuple(map(int, steps))
        )
        if text != result.wire:
            raise ValueError("Noncanonical pace command")
        return result

    @property
    def initial(self) -> int:
        if not self.target:
            return self.low
        return self.low + round(
            (self.high - self.low) * (self.target - self.slow) / (self.fast - self.slow)
        )

    def update(self, mv: int, interval_ns: int) -> int:
        if not self.low <= mv <= self.high or interval_ns <= 0:
            raise ValueError("Invalid cruise feedback")
        if not self.target:
            return mv
        error = self.target - 60e12 / interval_ns
        change = round(0.6 * error * (self.high - self.low) / (self.fast - self.slow))
        return max(self.low, min(self.high, mv + max(-45, min(45, change))))


def dispatch(
    motor: str, pace: float | None, cruise: float | None, profiles: Path
) -> Pace:
    if not re.fullmatch("[0-9]{2}", motor) or (pace is None) == (cruise is None):
        raise ValueError("Specify one motor and one pace or calibration voltage")

    def units(v: float) -> int:
        if (
            not math.isfinite(v)
            or not 0 < v < 10
            or abs(1000 * v - round(1000 * v)) > 1e-6
        ):
            raise ValueError("Use positive values with up to three decimals")
        return round(1000 * v)

    if cruise is not None:
        mv = units(cruise)
        return Pace(motor, 0, mv, mv, 0, 0)
    assert pace is not None
    data = json.loads((profiles / f"motor-{motor}" / "profile.json").read_text())
    if data["motor"] != motor or data["consist"] != CONSIST or data["version"] != 1:
        raise ValueError("Motor or consist mismatch")
    return Pace(
        motor,
        units(pace),
        data["low_mv"],
        data["high_mv"],
        data["slow_milli_lpm"],
        data["fast_milli_lpm"],
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Fly the requested intervals, then park at Station"
    )
    parser.add_argument("--motor", default="01")
    parser.add_argument("--flying-laps", type=int, choices=range(1, 6), required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--pace", type=float, help="laps per minute")
    group.add_argument(
        "--cruise", type=float, help="fixed cruise voltage for calibration"
    )
    parser.add_argument("--park", required=True, action="store_true")
    args = parser.parse_args()
    try:
        plan = dispatch(
            args.motor,
            args.pace,
            args.cruise,
            Path.home() / "train-data/reports/phase-3",
        )
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(args.flying_laps + 1, plan.wire)


if __name__ == "__main__":
    main()
