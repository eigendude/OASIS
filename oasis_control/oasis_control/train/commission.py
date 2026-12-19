################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station physical inputs. No simulation values or permission at startup."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import replace
from math import isfinite
from typing import Any

import numpy as np

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.measurement.electrical import center_mv
from oasis_control.train.control import PERIOD
from oasis_control.train.control import RESERVE as RESERVE
from oasis_control.train.control import SETTLE
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Limits
from oasis_control.train.control import Motion
from oasis_control.train.estimate import LAG
from oasis_control.train.estimate import Dynamics
from oasis_control.train.motor01 import Setting
from oasis_control.train.motor01 import Study
from oasis_control.train.objective import Objective
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import REST
from oasis_control.train.passages import EXTENDED
from oasis_control.train.passages import SPAN
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane


# Rear position in mm right of print center. Last usable entry and
# acceleration allowance are specific to the registered 201 mm face
STATION_PLANE: Plane = Plane(40, 105, 120)

# An 8 ms capture at 4 MS/s spans at least six complete Timer0 cycles.
# D4 is bit zero and D5 bit one. The prefix is the local monotonic end ns
BLOCK: int = 32_000
WINDOW: float = 0.008


def pin_count(data: bytes) -> int:
    """Decode a contiguous, forward D4/D5 sample window. Reject mixed cycles."""
    if len(data) != BLOCK:
        raise ValueError("incomplete pin block")
    if data.count(0) == BLOCK:
        return 0
    raw: np.ndarray = np.frombuffer(data, dtype=np.uint8)
    if np.any(raw & 0xFD):
        raise ValueError("direction or invalid pin level")
    edges: np.ndarray = np.flatnonzero(raw[1:] != raw[:-1]) + 1
    if raw[0]:
        edges = edges[1:]
    period: np.ndarray = np.diff(edges[::2])
    if len(period) < 6 or np.any(abs(period - 4096) > 48):
        raise ValueError("inconsistent PWM period")
    # Fast PWM is high for OCR0B + 1 of 256 ticks. Allow up to a quarter
    # of a bin for sampling and measurement error, never round a boundary
    high: np.ndarray = np.diff(edges)[::2][: len(period)]
    counts: np.ndarray = 256 * high / period - 1
    n: int = round(float(counts[0]))
    if not 0 < n < 255 or np.any(abs(counts - n) > 0.25):
        raise ValueError("ambiguous PWM width")
    return n


def positive(x: Any) -> float:
    if type(x) not in (int, float) or not isfinite(x) or x <= 0:
        raise ValueError("expected positive finite measurement")
    return float(x)


@dataclass(frozen=True)
class Run:
    """Fresh run and its independent time and per-feeder exposure ceilings."""

    control: Controller | Objective
    counts: frozenset[int]
    seconds: float
    amp2_seconds: float
    reserve: float = RESERVE

    # Remaining seconds from dispatch through verified rest and shutdown,
    # and corresponding normal-operation feeder proxy in A² s
    completion: float = 0
    load: float = 0

    def fits(self, elapsed: float, cost: float) -> bool:
        """Recheck before launch, including any proposed powered recovery."""
        if not self.completion:
            return True
        m: Motion = self.motion
        l: Limits = m.limits
        if m.retry and isinstance(self.control, Controller):
            # Only observed return discharges retry effort. Allow a full
            # blind return even when a position prediction looks favorable
            setting: Setting = self.control.study.target
            duty: float = max(setting.pwm, l.loaded) / 255
            if (
                m.energy + duty**2 * (setting.slowest + l.breakaway + self.reserve)
                >= l.retry_budget
            ):
                return False
        return (
            elapsed + self.completion < self.seconds
            and cost + self.load < self.amp2_seconds
            and m.suspect + l.breakaway <= l.exposure
        )

    def plan(self, travel: float, delay: float, park: bool = True) -> Run:
        """Budget one uninterrupted operation. Retry can use only surplus."""
        l: Limits = self.motion.limits
        # Launch from confirmed rest. Include a full electrical response
        # window and the slower of breakaway and four acceleration constants
        launch: float = (
            3 * SETTLE + WATCHDOG + max(l.breakaway, 4 * l.model.acceleration)
        )
        finish: float = 0
        if park:
            # Zero can take the filter settling time plus one sample age.
            # The rest deadline starts at that observation
            if l.verify < max(REST, 6 * l.model.brake):
                raise ValueError("insufficient time to verify braking")
            finish = SETTLE + WATCHDOG + l.verify
        transient: float = launch + finish + self.reserve
        # Plan cruise at the sustained-load warning, transients at the
        # hard cap. The live integral still charges actual peaks and gaps
        assert l.suspect_a is not None
        run: Run = replace(
            self,
            completion=transient + travel + delay,
            load=transient * l.max_amps**2 + (travel + delay) * l.suspect_a**2,
        )
        if not run.fits(REST + PERIOD, 0):
            raise ValueError(
                "insufficient time or feeder exposure to complete objective"
            )
        return run

    @property
    def motion(self) -> Motion:
        return self.control.motion


def configure(
    data: dict[str, Any],
    check: bool,
    *,
    mode: str = "",
    amount: float = 0,
    pwm: int | None = None,
    motor: str = "01",
    through: bool = False,
) -> Run:
    mode = mode or ("check" if check else "study")
    if check != (mode == "check"):
        raise ValueError("inconsistent operation")
    if mode not in (
        "check",
        "study",
        "pair",
        "lap",
        "drive",
        "return",
        "move",
        "accelerate",
        "park",
    ):
        raise ValueError("unknown operation")
    profile: str = (
        "check" if check else "study" if mode in ("study", "pair") else "motion"
    )
    required: tuple[str, ...] = (
        "motor",
        "mode",
        "counts",
        "start",
        "max_volts",
        "breakaway",
        "max_amps",
        "max_a2_s",
        "exposure",
        "seconds",
    )
    # Single starts can spend the whole budget at standstill. Position
    # checks still need the visible stopping bounds for this setting.
    bounded: bool = check or mode in ("drive", "move", "accelerate")
    if not bounded:
        required += ("suspect_a",)
    if profile == "study":
        required += (
            "speeds",
            "ladder",
            "acceleration",
            "drift",
            "parking",
        )
        if mode == "study":
            required += ("loaded", "retry_budget")
    missing: list[str] = [key for key in required if data.get(key) is None]
    if missing:
        raise ValueError("missing fields " + ", ".join(missing))
    if (
        motor not in {f"{n:02d}" for n in range(1, 10)}
        or data["motor"] != motor
        or data["mode"] != profile
    ):
        raise ValueError("wrong motor or operation")
    duration: float = positive(data["seconds"])
    budget: float = positive(data["max_a2_s"])
    cap: float = positive(data["max_amps"])
    reserve: float = max(RESERVE, positive(data.get("reserve", RESERVE)))
    warning: float | None = (
        positive(data["suspect_a"]) if data.get("suspect_a") is not None else None
    )
    volts: float = positive(data["max_volts"])
    start: int = data["start"]
    if pwm is not None:
        if profile != "motion" or pwm not in data.get("starts", [start]):
            raise ValueError("unqualified launch")
        start = pwm
    stall: float = positive(data["breakaway"])
    exposure: float = positive(data["exposure"])
    counts: frozenset[int] = frozenset(data["counts"])
    if (
        any(
            type(n) is not int or not 0 < n < 256 or center_mv(n) > volts * 1000
            for n in data["counts"]
        )
        or type(start) is not int
        or start not in counts
        or volts > MAX_MOTOR_VOLTAGE
        or (warning is not None and warning >= cap)
        or (warning is None and (not bounded or duration > exposure))
        or stall > exposure
        or duration <= reserve
        or budget <= cap**2 * reserve
    ):
        raise ValueError("inconsistent drive or exposure limits")
    if mode in ("drive", "move", "accelerate", "lap") or (check and amount):
        amount = positive(amount)
    elif amount:
        raise ValueError("unexpected argument")
    if through and mode != "lap":
        raise ValueError("through requires lap")
    if mode not in ("pair", "study", "park", "lap"):
        roll: int = data.get("roll", start) if check else start
        if type(roll) is not int or roll > start or (check and counts != {start, roll}):
            raise ValueError("need a launch and at most one lower rolling test")
        # A lower count may test sustained motion after witnessed departure.
        # No second start, lap prediction, scoring or automatic parking
        limits: Limits = Limits(
            start,
            start,
            roll,
            volts,
            cap,
            warning,
            start,
            Dynamics({}, 0, 0, 0, 0),
            0,
            0,
            stall,
            exposure,
            duration,
            0,
            0,
        )
        objective: Objective = Objective(Motion(limits), mode, amount)
        if mode in ("check", "drive") and amount:
            # Timed cuts occur on the first decision at or after the target.
            # Include one decision and the independent loss reserve
            window: float = amount + PERIOD + reserve
            timed: Run = Run(
                objective, counts, duration, budget, reserve, window, window * cap**2
            )
            if not timed.fits(REST + PERIOD, 0):
                raise ValueError("drive exceeds time budget or current exposure")
            # A feeder warning cannot exclude a stationary motor. Cover
            # the complete timed probe even with a learned warning.
            if check and window > exposure:
                raise ValueError("check exceeds stationary exposure including loss")
            return timed
        if mode in ("move", "accelerate"):
            zone = data["position"][str(start)]
            objective.delay = positive(zone["delay"])
            edge: float = zone["clear_to"]
            objective.visible = zone["visible_to"]
            objective.loss = max(reserve, positive(zone["loss"]))
            speed = positive(zone["max_speed"])
            tolerance = positive(zone["tolerance"])
            if (
                not isfinite(edge)
                or not isfinite(objective.visible)
                or objective.delay > LAG
                or not 2 * NOISE_MM < tolerance < amount
            ):
                raise ValueError("unresolved displacement")
            objective.clearance = edge
            dynamics = Dynamics(
                {start: speed},
                positive(zone["acceleration"]),
                positive(zone["brake"]),
                positive(zone["drift"]),
                positive(zone["coast_spread"]),
            )
            objective.motion.limits = replace(
                limits,
                model=dynamics,
                verify=positive(zone["verify"]),
                tolerance=tolerance - 2 * NOISE_MM,
            )
        return Run(objective, counts, duration, budget, reserve)

    p: dict[str, Any] = data["parking"]
    if not isinstance(p.get("transition", {}), dict):
        raise ValueError("need transition by cruise setting")
    speeds: dict[int, float] = {int(k): positive(v) for k, v in data["speeds"].items()}
    if counts != speeds.keys() or type(p["return_drive"]) is not bool:
        raise ValueError("need measured speeds and through permission")
    model: Dynamics = Dynamics(
        speeds,
        positive(data["acceleration"]),
        positive(p["brake"]),
        positive(data["drift"]),
        positive(p["coast_spread"]),
    )
    retry: float = duration
    if profile == "study":
        retry = positive(data["retry_budget"]) if "retry_budget" in data else 0
    limits = Limits(
        start,
        data.get("loaded", start) if profile == "study" else start,
        p["approach"],
        volts,
        cap,
        warning,
        p["crawl"],
        model,
        positive(p["goal"]),
        positive(p["tolerance"]),
        stall,
        exposure,
        retry,
        positive(p["verify"]),
        positive(p["approach_budget"]),
        p["return_drive"],
        {
            int(n): (positive(v), positive(mm))
            for n, (v, mm) in p.get("transition", {}).items()
        },
        reserve,
    )
    ladder: tuple[Setting, ...] = tuple(
        Setting(n, positive(low), positive(high), positive(a))
        for n, low, high, a in (data["ladder"] if profile == "study" else [])
    )
    if (
        (mode == "study" and len(ladder) < 2)
        or any(
            type(s.pwm) is not int or s.pwm not in counts or s.max_a > cap
            for s in ladder
        )
        or any(
            type(n) is not int or n not in counts
            for n in (limits.loaded, limits.approach, limits.crawl)
        )
        or limits.loaded < start
        or any(
            n not in speeds or floor > speeds[n] or n < limits.crawl
            for n, (floor, _) in limits.transition.items()
        )
        or speeds[limits.crawl] > speeds[limits.approach]
    ):
        raise ValueError("unqualified drive or approach")
    if mode in ("park", "lap"):
        objective = Objective(Motion(limits), mode, amount, through=through)
        if mode == "lap":
            low, high, delay = data["circuit"][str(start)]
            objective.fastest = positive(low)
            objective.slowest = positive(high)
            objective.delay = positive(delay)
            if not (
                amount.is_integer()
                and delay <= LAG
                and delay + 1 < low < high < 2 * low
                and amount * high + delay + reserve < duration
            ):
                raise ValueError("need distinct, bounded circuits")
            if through and not limits.return_drive:
                raise ValueError("through route unavailable")
            run: Run = Run(objective, counts, duration, budget, reserve)
            if through:
                return run.plan(amount * high, delay, park=False)
            cruise: float = objective.plan(limits.goal)
            approach: float = limits.approach_seconds(start, high - cruise)
            return run.plan((amount - 1) * high + cruise + approach, delay)
        return Run(objective, counts, duration, budget, reserve)
    if mode == "pair":
        ladder = tuple(s for s in ladder if s.pwm == 59)
        if len(ladder) != 1:
            raise ValueError("need one qualified 59 setting")
    control: Controller = Controller(
        Motion(limits), Study(ladder), Passages(STATION_PLANE)
    )
    run = Run(control, counts, duration, budget, reserve)
    if mode == "pair":
        target: Setting = ladder[0]
        if start > target.pwm:
            raise ValueError("need qualified departure at pair setting")
        cruise = limits.approach_cruise(target.pwm, target.fastest, STATION_PLANE)
        # The third exposure starts the final return. Historical processing
        # runs during cruise and must finish before the slowdown decision
        if cruise <= EXTENDED + SPAN + PERIOD:
            raise ValueError("insufficient cruise to resolve final crossing")
        approach = limits.approach_seconds(target.pwm, target.slowest - cruise)
        # One return establishes the anchor, two more complete the pair
        return run.plan(3 * target.slowest + cruise + approach, 0)
    return run
