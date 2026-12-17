################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Motor 01 drive evidence and exposure-based approach control."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from statistics import median
from typing import Any

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.pace import CONSIST
from oasis_control.train.placement import FRESH_NS


# Coordinates are matched image indices in ms along L67, never elapsed time
# on the current circuit. The five Hallway gates bracket the far loop and S.
LAYOUT: str = "S30-L10-R2-S8-R2-L4-R2-S8-R2-L10"
GATES: dict[str, int] = {
    "exit": 0,
    "outbound": 3150,
    "far_bend": 12820,
    "s_grade": 16750,
    "return": 21750,
    "bend": 25280,
    "straight": 26250,
    "apex": 28350,
    "last_turn": 30880,
    "bridge": 36600,
    "crossing": 41000,
}
SECTIONS: tuple[str, ...] = tuple(GATES)
# Only normal cruise settings with physical passage evidence. Higher search
# counts and the special short climbing settings retain their own interlocks.
COUNTS: float = 1023 * MOTOR_DUTY_CYCLE_PER_VOLT
NS: int = 1_000_000_000
# Cover a full dispatch lease in addition to the observed response delay
DISPATCH: float = FRESH_NS / NS


@dataclass(frozen=True)
class Passage:
    """One witnessed pass, or one loaded failure with its original identity.

    Direction is the sign of the requested voltage. Pace is the ratio of
    reference travel to elapsed time. Starts have zero entry pace. Electrical
    magnitudes are the D5 software count, filtered volts and paired RMS amps.
    """

    run: str
    section: str
    direction: int
    start: bool
    pwm: int
    rail: float
    station: float
    far: float
    entry: float
    pace: float
    passed: bool

    def __post_init__(self) -> None:
        """Reject implausible or unloaded samples before they enter the model."""
        if not (
            self.run
            and self.section in SECTIONS
            and self.direction in (-1, 1)
            and type(self.start) is bool
            and type(self.passed) is bool
            and type(self.pwm) is int
            and 0 < self.pwm <= 153
            and 0 < self.rail <= 7.3
            and 0 <= self.station <= 0.45
            and 0 <= self.far <= 0.30
            and (self.station > 0.14 or self.far > 0.06)
            and 0 <= self.entry <= 4
            and 0 <= self.pace <= 4
            and (not self.passed or self.pace > 0)
        ):
            raise ValueError("Invalid drive evidence")


def upper(values: list[float]) -> float:
    """Empirical upper decile including variation between runs."""
    return sorted(values)[math.ceil(0.9 * len(values)) - 1]


class Profile:
    def __init__(self, data: dict[str, Any]) -> None:
        if (data["motor"], data["consist"], data["layout"], data["version"]) != (
            "01",
            CONSIST,
            LAYOUT,
            1,
        ):
            raise ValueError("Different drive calibration")
        delays: list[float] = data["delay_s"]
        if not delays or not all(0 < delay <= 2 for delay in delays):
            raise ValueError("Missing rail response times")
        self.delay: float = upper(delays)
        self.history: dict[tuple[str, int, bool], list[Passage]] = {}
        for row in data["passes"]:
            self.add(Passage(**row))

    def add(self, p: Passage) -> None:
        self.history.setdefault((p.section, p.direction, p.start), []).append(p)

    def choose(
        self,
        section: str,
        direction: int,
        start: bool,
        entry: float,
        desired: float,
        load: float,
        minimum: int,
        cap: int,
    ) -> tuple[int, float]:
        """Choose a demonstrated count. A failed pass cannot set a target."""
        rows: list[Passage] = self.history.get((section, direction, start), [])
        good: list[Passage] = [r for r in rows if r.passed and r.pwm <= cap]
        if not good or minimum >= cap:
            return minimum, 0.0
        # Compare like approaches. Reserve the high end of the observed
        # count spread when entry speed or feeder load varies.
        relevant: list[Passage] = [
            r
            for r in good
            if abs(r.entry - entry) <= 0.25
            and (not load or abs(r.station + r.far - load) <= 0.08)
        ] or good
        lost: list[Passage] = [
            r
            for r in rows
            if not r.passed
            or (not start and r.pace < 0.8 * r.entry and abs(r.entry - entry) <= 0.25)
        ]
        floor: int = max(
            [
                r.pwm
                for r in lost
                if not r.passed or len({s.run for s in lost if s.pwm == r.pwm}) >= 2
            ],
            default=0,
        )
        effective: list[Passage] = [
            r for r in good if r.pwm > floor and (start or r.pace >= 0.8 * r.entry)
        ]
        if not effective:
            return minimum, 0.0
        matches: list[Passage] = [
            r for r in relevant if r in effective and (start or r.pace >= desired)
        ]
        if not matches:
            matches = [r for r in effective if start or r.pace >= desired] or effective
        # Use each independent run once. Prefer the lowest effective
        # count per run and reserve the spread up to the upper decile.
        per_run: dict[str, int] = {}
        for r in matches:
            per_run[r.run] = min(r.pwm, per_run.get(r.run, r.pwm))
        counts: list[float] = list(per_run.values())
        target: int = int(upper(counts))
        if not start and not floor:
            # A faster calibration alone is no evidence of extra demand
            # at a slower requested pace.
            typical: float = median(r.pace for r in relevant)
            if desired <= typical and entry >= 0.9 * desired:
                target = min(target, min(r.pwm for r in matches))
        if target <= minimum:
            return minimum, 0.0
        rails: list[float] = [r.rail for r in effective if r.pwm == target]
        return target, min(rails)


class Approach:
    """One fresh, ordered series of view matches for the current circuit."""

    def __init__(self) -> None:
        self.points: deque[tuple[int, int, int]] = deque()
        self.writer: str = ""
        self.last: int = 0
        self.speed: float = 0.0
        self.slow: bool = False

    def observe(self, writer: str, m: dict[str, Any], source: int, wall: int) -> None:
        try:
            t, pair, crc = m["stamp_ns"], m["route"], m["fingerprint"]
            x, score, rival = pair
            if type(t) is int and t <= self.last:
                return
            if not (
                writer
                and (not self.writer or writer == self.writer)
                and type(t) is int
                and 0 < t <= source <= wall < t + FRESH_NS
                and type(crc) is int
                and type(x) is int
                and 0 <= x < 41867
                and m["landmark"] == "return-bend"
                and 0.90 <= m["tag"] <= 1
                and 0.55 <= score <= 1.0001
                and 0 <= rival <= score - 0.12
                and all(z[2] != crc for z in self.points)
            ):
                raise ValueError
        except (TypeError, KeyError, ValueError):
            self.points.clear()
            self.slow = False
            self.speed = 0.0
            return
        if self.points:
            old, u, _ = self.points[-1]
            # Allow one reference frame of jitter at 15 Hz
            if t - old >= FRESH_NS or not -70 <= x - u <= 3 * (t - old) / 1e6 + 70:
                self.points.clear()
        self.last, self.writer = t, writer
        self.points.append((t, x, crc))
        while t - self.points[0][0] > NS:
            self.points.popleft()
        self.speed = 0.0
        self.slow = False
        if len(self.points) < 5 or t - self.points[0][0] < 300_000_000:
            return
        mid, v, _ = self.points[-5]
        if x <= self.points[-2][1] or x - v < 130:
            return
        self.speed = (x - v) * 1e6 / (t - mid)
        a, b, _ = self.points[0]
        # Compare two disjoint spans and require continued advance in
        # both halves of the slower span. Never accelerate from rest.
        self.slow = (
            mid - a >= 300_000_000
            and v > b
            and v < self.points[-3][1] < x
            and self.speed < 0.78 * (v - b) * 1e6 / (mid - a)
        )


def voltage(count: int) -> float:
    """Center a count within the bridge's truncation interval."""
    return round((count + 0.5) / COUNTS, 3)


class RouteDrive:
    """Shared by the two independent roles, with no file I/O during motion."""

    def __init__(self, profile: Profile) -> None:
        self.profile: Profile = profile
        self.view: Approach = Approach()
        self.section: str = ""
        self.trial: int = 0
        self.last: int = 0
        self.base: float = 0.0
        self.at: int = 0
        self.gate: int = 0
        self.end: int = 0
        self.wanted: int = 0
        self.floor: float = 0.0
        self.applied: int = 0
        self.responded: int = 0
        self.entered: int = 0
        self.previous: float = 0.0
        self.last_exit: int = 0
        self.launch: int = 0
        self.launch_count: int = 0
        self.launch_rail: float = 0.0
        self.history: deque[tuple[int, int, float]] = deque(maxlen=40)
        self.entry_speed: float = 0.0
        self.timeout: int = 0
        self.observed: tuple[int, int, int, float, float, float, float] | None = None
        self.last_index: int = -1

    def _change(self, plan: Any, target: float, now: int) -> None:
        # Keep one lease for dispatch and the existing 2 V/s reduction
        # envelope. Neither this change nor confirmation resets progress.
        plan.prior_v, plan.rolling_v = plan.rolling_v, target
        decay: float = max(0.0, plan.prior_v - target) / 2
        plan.changing_until = now + FRESH_NS + int(decay * NS)
        plan.rail_until = plan.changing_until + NS
        plan.rail_tail = plan.prior_v

    def departure(self, plan: Any, now: int) -> None:
        if self.launch == plan.began:
            return
        self.launch = plan.began
        section: str = "exit"
        if getattr(plan, "front_start", False):
            section = "bridge"
        elif getattr(plan, "last_turn", False):
            section = "last_turn"
        elif getattr(plan, "barrier", False):
            section = "return"
        elif getattr(plan, "bend", False):
            section = "bend"
        elif getattr(plan, "outbound", False):
            section = "outbound"
        elif plan.start_clear:
            section = "bridge" if hasattr(plan, "arc") else "s_grade"
        sign: int = 1 if plan.forward else -1
        self.launch_count, self.launch_rail = self.profile.choose(
            section,
            sign,
            True,
            0.0,
            0.0,
            0.0,
            0,
            61 if plan.start_clear or sign < 0 else 53,
        )
        plan.events.append(
            {
                "phase": "drive_launch",
                "monotonic_ns": now,
                "section_name": section,
                "direction": sign,
                "breakaway_pwm": self.launch_count,
                "breakaway_rail_v": self.launch_rail,
                "target_v": plan.target,
            }
        )

    def update(self, plan: Any, s: dict[str, Any], now: int, wall: int) -> str:
        if plan.hold or plan.braking or plan.edge or plan.unknown or not plan.began:
            return ""
        if not plan.exit_time:
            self.departure(plan, now)
        if not plan.forward or not plan.active or not s.get("feedback_fresh"):
            return ""
        h = s["header"]["stamp"]
        status: int = h["sec"] * NS + h["nanosec"]
        pwm: int = int(abs(s["duty_cycle"]) * 1023)
        rail: float = s["measured_voltage"]
        if not 0 <= wall - status < FRESH_NS:
            return ""
        if not self.history or status > self.history[-1][0]:
            self.history.append((status, pwm, rail))
        scan, a, b = plan.route.scan
        ready: bool = bool(
            0 <= wall - scan < FRESH_NS
            and not plan.route.idle
            and (a > 0.14 or b > 0.06)
            and a <= 0.45
            and b <= 0.30
            and now < plan.view.until
            and plan.view.recording
            and not plan.vision_lost
            and not plan.view.lost_at
            and not plan.coverage.anchor
            and rail >= 1.5
        )
        if not plan.departed or not plan.exit_time:
            return ""
        v: Approach = self.view
        if (
            not ready
            or not v.points
            or wall - v.last >= FRESH_NS
            or (self.last and v.last - self.last >= FRESH_NS)
            or (self.observed and self.observed[2] != pwm)
        ):
            self.observed = None
        if self.trial != plan.trial:
            self.trial = plan.trial
            self.base = plan.rolling_v
            self.last_exit = self.end = self.at = 0
            self.last_index = -1
            self.observed = None
            self.section = ""
        if self.at:
            if (
                status > self.at
                and pwm == self.wanted
                and s["requested_voltage"] == plan.rolling_v
            ):
                if not self.applied:
                    self.applied = status
                elif (
                    not self.responded
                    and rail >= self.floor
                    and rail >= self.previous + 0.02
                ):
                    self.responded = status
                    plan.events.append(
                        {
                            "phase": "drive_response",
                            "monotonic_ns": now,
                            "section_name": self.section,
                            "pwm": pwm,
                            "applied_ns": self.applied,
                            "rail_ns": status,
                            "rail_v": rail,
                        }
                    )
            if wall - self.at > self.timeout and not self.responded:
                return "drive_response_unverified"
        if not (
            ready
            and v.points
            and 0 <= wall - v.last < FRESH_NS
            and v.last > self.last
            and plan.view.away
            and not plan.entered
            and not plan.proving_step
        ):
            return ""
        prior_view = self.last
        self.last = v.last
        x: int = v.points[-1][1]
        # Require independent agreement with the ordered feeder excursion
        if not (
            (plan.route.stage in (1, 2) and 0 < x < 15000)
            or (plan.route.stage == 3 and 10500 < x < 35500)
            or (plan.route.stage == 4 and 27500 < x < 41000)
        ):
            self.observed = None
            return ""
        # A stationary matched body with continuous paired load is a stop,
        # even if changing feeder ratios would let the route clock continue.
        if len(v.points) >= 8 and v.last - v.points[0][0] >= 600_000_000:
            span: list[int] = [z[1] for z in v.points]
            if max(span) - min(span) <= 70:
                return "route_no_progress"
        index: int = max(i for i, name in enumerate(SECTIONS) if GATES[name] <= x)
        if index > self.last_index:
            if self.observed and index == self.last_index + 1:
                start, pos, n, volts, left, right, entry = self.observed
                elapsed: float = (v.last - start) / NS
                if elapsed > 0 and 0 < (x - pos) / 1000 / elapsed < 4:
                    self.profile.add(
                        Passage(
                            "current",
                            SECTIONS[self.last_index],
                            1,
                            False,
                            n,
                            volts,
                            left,
                            right,
                            entry,
                            (x - pos) / 1000 / elapsed,
                            True,
                        )
                    )
            self.observed = None
            self.last_index = index
            if (
                x - GATES[SECTIONS[index]] <= 200
                and 0 < v.speed < 4
                and 0 < pwm <= 153
                and 0 < rail <= 7.3
            ):
                self.observed = (v.last, x, pwm, rail, a, b, v.speed)
        if self.at and not self.entered and x >= self.gate:
            prior = [row for row in self.history if 0 <= v.last - row[0] < FRESH_NS]
            valid: bool = bool(
                prior
                and self.responded
                and self.responded < v.last
                and 0 < v.last - prior_view < FRESH_NS
                and x - self.gate <= 450
                and prior[-1][1] == self.wanted
                and prior[-1][2] >= self.floor
            )
            plan.events.append(
                {
                    "phase": "drive_entry",
                    "monotonic_ns": now,
                    "section_name": self.section,
                    "landmark_ms": x,
                    "exposure_ns": v.last,
                    "before_entry": valid,
                    "entry_sample": prior[-1] if prior else None,
                }
            )
            if not valid:
                return "drive_late_at_entry"
            self.entered = v.last
        if len(v.points) < 5 or v.speed <= 0:
            return ""
        if self.end:
            if x < self.end or not self.entered or not self.responded or v.slow:
                return ""
            if v.points[-5][1] < self.end or v.speed < 0.6 * self.entry_speed:
                return ""
            plan.events.append(
                {
                    "phase": "drive_exit",
                    "monotonic_ns": now,
                    "section_name": self.section,
                    "landmark_ms": x,
                    "exposure_ns": v.last,
                    "speed": v.speed,
                    "entry_ns": self.entered,
                    "pwm": pwm,
                    "rail_v": rail,
                }
            )
            self.last_exit = self.end
            self.at = self.end = 0
            if not plan.prior_v and x < 36600:
                self._change(plan, self.base, now)
            return ""
        if (
            plan.prior_v
            or plan.rolling_v > 2.85
            or s["ramped_voltage"] != plan.rolling_v
        ):
            return ""
        # Never borrow a rolling-only step, disturb a descending reference
        # or alter a constant-count calibration. The first speed-search
        # plateau is already at the highest proven ordinary cruise count.
        cap: int = 59
        if plan.pace:
            if not plan.pace.target:
                return ""
            cap = min(cap, int(plan.pace.high / 1000 * COUNTS))
        if pwm >= cap:
            return ""
        desired: float = (
            plan.pace.target * 41.866 / 60000
            if plan.pace and plan.pace.target
            else self.base / 2.74
        )
        for name, next_name in zip(SECTIONS, SECTIONS[1:]):
            gate: int = GATES[name]
            end: int = GATES[next_name]
            if end <= x or end <= self.last_exit:
                continue
            slowdown: bool = gate <= x and v.slow and x + 600 * v.speed < end
            if gate <= x and not slowdown:
                continue
            count, floor = self.profile.choose(
                name, 1, False, v.speed, desired, a + b, pwm, cap
            )
            if (
                not slowdown
                and not any(
                    not r.passed or r.pwm <= pwm and r.pace < desired
                    for r in self.profile.history.get((name, 1, False), [])
                )
                and v.speed >= 0.90 * desired
            ):
                continue
            if count <= pwm or not floor:
                continue
            target: float = voltage(count)
            # Slew is 1 V/s. Budget observed residual delay, dispatch,
            # exposure age and one 15 Hz image before the gate.
            lead: float = target - s["ramped_voltage"] + self.profile.delay + DISPATCH
            age: float = (wall - v.last) / NS
            eta: float = (gate - x) / 1000 / v.speed - age
            if not slowdown and eta > lead + 1 / 15:
                continue
            if not slowdown and eta < target - plan.rolling_v + self.profile.delay:
                continue
            self.at = wall
            self.section = name
            self.end = end
            self.gate = gate
            self.wanted = count
            self.floor = floor
            self.previous = rail
            self.applied = self.responded = 0
            self.entered = v.last if slowdown else 0
            self.entry_speed = v.speed
            self.timeout = round((lead + DISPATCH) * NS)
            self._change(plan, target, now)
            plan.events.append(
                {
                    "phase": "drive_increase",
                    "monotonic_ns": now,
                    "section_name": name,
                    "exposure_ns": v.last,
                    "landmark_ms": x,
                    "gate_ms": gate,
                    "speed": v.speed,
                    "eta_s": None if slowdown else eta,
                    "lead_s": lead,
                    "paired_ns": scan,
                    "station_a": a,
                    "far_a": b,
                    "previous_pwm": pwm,
                    "previous_v": rail,
                    "target_pwm": count,
                    "target_v": target,
                    "reason": "moving_slowdown" if slowdown else "approach",
                }
            )
            break
        return ""
