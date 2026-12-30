################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Finite motor commands and electrical evidence for the Station writer."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.measurement.electrical import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.measurement.electrical import MOTOR_VOLTAGE_ZERO_EPSILON as ZERO
from oasis_control.measurement.electrical import bridge_count
from oasis_control.measurement.electrical import center_mv
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train import regulation
from oasis_control.train.programmed import programmed
from oasis_control.train.protection import MAX_INDICATED_A
from oasis_control.train.protection import check_branch as check_branch
from oasis_control.train.protection import meter_values


# Same-host bridge admission and independent Uno timeout, in seconds
DISPATCH: float = 0.1
# Operator-selected age in seconds for unchanged resident drive commands.
# The owner iteration and every transition still use the dispatch budget.
DRIVE_RENEWAL: float = 0.2
LEASE: float = 0.25
LEASE_NS: int = round(LEASE * 1e9)
# At 25 and 30 Hz these allow jitter but exclude a full missed period
GAP_NS: dict[str, int] = {"uno": 65000000, "raw": 55000000, "filtered": 55000000}
# Maximum relative shift of wall and steady clocks, one writer tick
CLOCK_SHIFT: float = 0.05

# The bridge input range is independent of the connected load. Require
# enough ADC headroom to observe either tap driven continuously high.
BRIDGE_V: tuple[float, float] = (5.5, 30.0)
# Plausibility only. ATmega328P 1.0–1.2 V bandgap, 4.5–5.5 V reference.
REFERENCE: tuple[float, float] = (1023 / 5.5, 1023 * 1.2 / 4.5)

# Independent of the installed study. See station-electrical.md
LIMITS: Row = {
    "absolute_v": MAX_MOTOR_VOLTAGE,
    "bridge_v": list(BRIDGE_V),
    "reference_codes": list(REFERENCE),
    "origin": "Station writer and MCU watchdog, Pololu 18v15, ATmega328P and installed divider scales. See station-electrical.md",
    "tap_headroom": "Supply below both full-scale tap indications",
    "protocol": "Forward only. Zero endpoints, 3 to 60 visits within 90 s of recorder coverage. Each dwell must exceed the lease",
    "zero_v": ZERO,
    "dispatch_s": DISPATCH,
    "lease_s": LEASE,
    "gap_ns": GAP_NS,
    "clock_shift_s": CLOCK_SHIFT,
    "supervision": "Same live neutral pad with B, sole writer, renewed local request, recorder and MCU watchdog",
    "evidence": "22 timer words, 10 samples per tap, exact raw and filtered feeder pairs, signed A4 minus A3",
}


def duty(pwm: int) -> float:
    """Return the center of the requested Float32 bin through the live path."""
    v: float = center_mv(pwm) / 1000
    if v > MAX_MOTOR_VOLTAGE or bridge_count(v) != pwm:
        raise ValueError(f"Unsupported PWM {pwm}")
    return v * MOTOR_DUTY_CYCLE_PER_VOLT


def preview(request: Row, equipment: Row) -> Row:
    """Validate a staged sequence. Additional stops can only restrict it."""
    steps: list[list[int]] = request.get("steps", [])
    stops: Row = request["stops"]
    # Reject missing, misspelled and nonphysical constraints before leasing.
    required: set[str] = {
        "rail_v",
        "irms",
        "branch_a",
        "branch_v",
        "idle_rms_v",
        "idle_after_s",
        "supply_v",
        "bandgap",
        "reference_fraction",
    }
    if (
        set(stops) != required
        or stops.get("irms") != IRMS
        or (
            "policy" in request
            and (
                request["policy"].get("irms") != IRMS
                or not 0 < request["policy"].get("sum_a", 0) <= MAX_INDICATED_A
            )
        )
        or not isinstance(request["topology"], str)
        or any(
            type(v) not in (float, int)
            for k, v in stops.items()
            if k not in ("irms", "supply_v", "bandgap")
            and not (k == "idle_rms_v" and v is None)
        )
        or stops["branch_a"] > MAX_INDICATED_A
        or not request["basis"]
        or not request["topology"]
        or not 0 <= stops["idle_after_s"] < float("inf")
        or not 0 < stops["reference_fraction"] < 1
        or not 0 < stops["rail_v"] <= MAX_MOTOR_VOLTAGE
        or not all(0 < stops[k] < float("inf") for k in ("branch_a", "branch_v"))
        or (
            stops["idle_rms_v"] is not None
            and not 0 < stops["idle_rms_v"] <= stops["branch_v"]
        )
        or not all(
            isinstance(stops[k], list)
            and len(stops[k]) == 2
            and all(type(v) in (int, float) for v in stops[k])
            and 0 < stops[k][0] < stops[k][1] < float("inf")
            for k in ("supply_v", "bandgap")
        )
    ):
        raise ValueError("Invalid plan restrictions or provenance")
    reasons: list[str] = []
    if not request["equipment"] or equipment.get("equipment") != request["equipment"]:
        reasons.append("Wrong equipment")
    for key in (
        "cutoff",
        "containment",
        "takeover",
        "max_volts",
        "max_amps",
        "seconds",
        "exposure",
        "max_a2_s",
        "cooling",
        "valid_until",
        "loss_seconds",
    ):
        if equipment.get(key) is not None:
            reasons.append(
                f"Review installed restriction {key}={equipment[key]} before use"
            )
    if "route" in request:
        return event_plan(request, equipment, reasons)
    if not isinstance(steps, list) or not 3 <= len(steps) <= 60:
        raise ValueError("Expected 3 to 60 explicit [count, milliseconds] pairs")
    commands: list[Row] = []
    for step in steps:
        if (
            not isinstance(step, list)
            or len(step) != 2
            or any(type(n) is not int for n in step)
        ):
            raise ValueError("Counts and milliseconds must be integers")
        p, ms = step
        if (
            not 0 <= p < 255
            or not LEASE * 1000 < ms <= 90000
            or (not p and ms <= stops["idle_after_s"] * 1000)
        ):
            reasons.append(f"Unsupported PWM or dwell {step}")
            continue
        try:
            value: float = duty(p)
        except ValueError as exc:
            reasons.append(str(exc))
            continue
        commands.append({"pwm": p, "ms": ms, "duty": value, "target_mv": center_mv(p)})
    if (
        steps[0][0]
        or steps[-1][0]
        or any(a[0] == b[0] for a, b in zip(steps, steps[1:]))
    ):
        reasons.append("Begin and end at zero with distinct consecutive visits")
    duration: float = sum(t for _, t in steps) / 1000
    if duration > 90:
        reasons.append("Plan exceeds recorder coverage")
    cap: float = max((a["target_mv"] for a in commands), default=0) / 1000
    if not cap:
        reasons.append("Use observation for passive recording")
    return {
        "request": request,
        "topology": request["topology"],
        "commands": commands,
        "seconds": duration,
        "positive_s": sum(ms for p, ms in steps if p) / 1000,
        "rail_ceiling_v": stops["rail_v"],
        "limits": LIMITS,
        "equipment": equipment,
        "issues": reasons,
    }


# Long acquisitions reserve another 45 s for discovery and shutdown
MAX_SECONDS: int = 420
# The ordinary worker holds the existing vision light for at most one hour.
# Keep its original margin for acquisition, setup and withdrawal.
AUX_MARGIN: int = 180
MAX_DRIVE_SECONDS: int = 3600 - AUX_MARGIN


def event_plan(request: Row, equipment: Row, issues: list[str]) -> Row:
    """A bounded route of unsigned magnitudes. Only the final approach and stop may skip ahead."""
    route: list[int] = request["route"]
    seconds: int = request["seconds"]
    # Only the canonical resident mission may include an intermediate
    # zero. All other event routes still have exactly one powered segment.
    mission: bool = request.get("drive", {}).get("station") is True
    maximum: int = MAX_DRIVE_SECONDS if request.get("drive") else MAX_SECONDS
    if (
        "steps" in request
        or type(seconds) is not int
        or not 1 <= seconds <= maximum
        or not isinstance(route, list)
        or not 3 <= len(route) <= 60
        or (
            mission
            and (len(route) not in (5, 6) or route[-3] != 0 or route[-2] != route[-4])
        )
        or any(
            type(p) is not int
            or not (0 < p < 255 or (mission and i == len(route) - 3 and p == 0))
            for i, p in enumerate(route[1:-1], 1)
        )
        or type(route[0]) is not int
        or type(route[-1]) is not int
        or route[0]
        or route[-1]
        or any(a == b for a, b in zip(route, route[1:]))
        or request["stops"]["idle_rms_v"] is None
    ):
        raise ValueError("Invalid event route or duration")
    return {
        "request": request,
        "equipment": equipment,
        "issues": issues,
        "topology": request["topology"],
        "seconds": seconds,
        "positive_s": seconds,
        "commands": [
            {"pwm": p, "duty": duty(p), "target_mv": center_mv(p)} for p in route
        ],
        "limits": {
            **LIMITS,
            **({"drive_renewal_s": DRIVE_RENEWAL} if request.get("drive") else {}),
            "protocol": (
                "Station, one approach, verified zero and at most one correction"
                if mission
                else "Event route, one start, ordered transitions or early return, terminal zero"
            ),
        },
        "rail_ceiling_v": request["stops"]["rail_v"],
    }


@dataclass
class Evidence:
    """Inspect every receipt. Only complete source times can renew authority."""

    stops: Row
    last: dict[str, int] = field(default_factory=dict)
    unmatched: dict[int, str] = field(default_factory=dict)
    rms: dict[str, tuple[float, float]] = field(default_factory=dict)
    observed: int | None = None
    initial_bandgap: int = 0
    zero_ns: int = 0
    confirmed: int = 0
    prior: int = 0
    target: int = 0
    changed: int = 0

    # D4 survives a zero count. During selection accept the old pin at
    # verified zero only until the first matching post-command aperture
    direction: int = 1
    selecting: bool = False
    polarity_ns: int = 0
    first_signed_ns: int = 0
    first_zero_ns: int = 0

    def select(self, direction: int, ns: int) -> None:
        if direction not in (-1, 1) or self.target or not self.zero_ns:
            raise ValueError("Selection requires verified zero")
        self.request(0, ns)
        self.direction = direction
        self.selecting = True

    def request(self, pwm: int, ns: int) -> None:
        self.prior, self.target = self.target, pwm
        self.changed = ns
        if pwm:
            self.polarity_ns = self.first_signed_ns = 0
        self.first_zero_ns = 0
        self.confirmed = self.zero_ns = 0

    def check(self, rows: list[Row], now: int) -> None:
        for r in rows:
            k: str = r["kind"]
            if k not in ("uno", "raw", "filtered"):
                continue
            t: int = r["ns"]
            prev: int = self.last.get(k, 0)
            if r["quality"] not in ("ok", "startup") or not 0 < t <= now or t <= prev:
                raise ValueError(f"{k} invalid, duplicate or reordered {t}")
            # A missing acquisition cannot be replaced by a more recent one
            if prev and t - prev > GAP_NS[k]:
                raise ValueError(f"{k} gap {t - prev} ns exceeds {GAP_NS[k]} ns")
            self.last[k] = t
            if k == "uno":
                self.rail(r)
                continue
            v: list[float] = meter_values(r)
            for i in range(2):
                check_branch(
                    i + (4 if k == "raw" else 0),
                    (v[i], v[i + 2], v[i + 4], True),
                    self.stops,
                )
            # One reader may drain ahead of the other. Once this ordered
            # stream passes an unmatched opposite stamp it can no longer
            # complete that scan. A later pair cannot hide the loss.
            if any(other != k and stamp < t for stamp, other in self.unmatched.items()):
                raise ValueError(f"Missing matching meter report before {k} {t}")
            self.rms[k] = (v[0], v[1])
            if t in self.unmatched:
                if self.unmatched.pop(t) == k:
                    raise ValueError("Repeated meter branch")
                self.last["pair"] = t
            else:
                self.unmatched[t] = k
            if (
                self.stops["idle_rms_v"] is not None
                and not self.target
                and (
                    not self.prior
                    or t - self.changed > self.stops["idle_after_s"] * 1e9
                )
                and max(v[:2]) > self.stops["idle_rms_v"]
            ):
                raise ValueError(f"{k} idle RMS conflicts with zero {v[:2]}")
        if any(now - t >= LEASE_NS for t in self.unmatched):
            raise ValueError("Missing matching meter report")

    def fresh(self, now: int) -> None:
        for key in ("uno", "pair"):
            if not 0 <= now - self.last.get(key, -LEASE_NS) < LEASE_NS:
                raise ValueError(
                    f"Missing or expired {key}, age {now - self.last.get(key, 0)} ns, limit {LEASE_NS} ns"
                )
        if self.changed and now - self.changed >= LEASE_NS and not self.confirmed:
            raise ValueError("No Timer0 acknowledgment")

    def rail(self, r: Row) -> None:
        raw: tuple[int, ...] = r["snapshot"]
        ns: int = r["ns"]
        if (
            len(raw) != 22
            or raw[7] != 10
            or raw[19] != 2
            or ns != raw[0] * 10**9 + raw[1] * 1000
            or not r.get("firmware_reported")
            or max(raw[13], raw[17]) >= 1023
            or r["omission_v"] is None
            or not 0 <= r["omission_v"] < float("inf")
            or not all(0 <= tap < float("inf") for tap in r["tap_v"])
        ):
            raise ValueError(f"Invalid ADC support {ns}")
        supply: float | None = r["supply_v"]
        typical: float | None = r.get("supply_typical_v")
        if supply is None or typical is None or not 0 < typical < float("inf"):
            raise ValueError(f"Missing A0 measurement support {ns}")
        blue, green, scale = r["lsb_v"]
        if (
            not all(0 < v < float("inf") for v in (blue, green, scale))
            or typical != raw[19] * scale
            or not BRIDGE_V[0] <= supply <= BRIDGE_V[1]
            or supply >= 1023 * min(blue, green, scale)
            or not REFERENCE[0] <= raw[8] <= REFERENCE[1]
        ):
            raise ValueError(f"Supply, tap headroom or reference invalid at {ns}")
        low, high = self.stops["supply_v"]
        if not low <= supply <= high:
            raise ValueError(
                f"Study supply {supply} V at {ns}, typical ADC {typical} V"
            )
        low, high = self.stops["bandgap"]
        self.initial_bandgap = self.initial_bandgap or raw[8]
        if (
            not low <= raw[8] <= high
            or abs(raw[8] - self.initial_bandgap)
            > self.initial_bandgap * self.stops["reference_fraction"]
        ):
            raise ValueError(
                f"Bandgap scale {raw[8]} from {self.initial_bandgap} at {ns}"
            )
        v: float = self.direction * r["v"]
        if len(r["tap_v"]) != 2 or not -ZERO <= v <= min(
            MAX_MOTOR_VOLTAGE, self.stops["rail_v"]
        ):
            raise ValueError(f"Rail limit {r['v']} V at {ns}")
        actual: int = programmed(raw[9], raw[10])
        if actual != r["pwm"]:
            raise ValueError("Direction or timer disagreement")
        if bool(raw[9] & 0x1000) != (self.direction < 0):
            if (
                self.selecting
                and not actual
                and abs(v) <= ZERO
                and max(r["tap_v"]) <= ZERO
            ):
                return
            raise ValueError("Direction or timer disagreement")
        p: int = actual * self.direction
        self.observed = actual
        if p != self.target:
            if p == self.prior and not self.confirmed and ns - self.changed < LEASE_NS:
                return
            raise ValueError(f"Unexpected Timer0 {p}, requested {self.target}")
        if ns - (raw[5] // 2 + 588) * 1000 <= self.changed:
            return
        self.selecting = False
        if not self.confirmed:
            self.confirmed = ns
        if p:
            active, inactive = (
                r["tap_v"] if self.direction < 0 else reversed(r["tap_v"])
            )
            if inactive > ZERO:
                raise ValueError("Signed output or inactive tap")
            if (
                ZERO < v <= supply
                and active > ZERO
                and abs(active - inactive - v) <= ZERO
            ):
                self.first_signed_ns = self.first_signed_ns or ns
                self.polarity_ns = ns
            elif self.polarity_ns:
                raise ValueError("Lost signed rail response")
        if p and ns - self.changed >= LEASE_NS:
            # Unipolar mean and peak are bounded by the observed supply
            if self.polarity_ns != ns:
                raise ValueError("Signed output or inactive tap")
        if p == 0 and abs(r["v"]) <= ZERO and max(r["tap_v"]) <= ZERO:
            self.first_zero_ns = self.first_zero_ns or ns
            self.zero_ns = ns
        elif ns - self.changed >= LEASE_NS and (not p or v <= ZERO):
            raise ValueError("Missing signed response or withdrawal")
        else:
            self.zero_ns = 0


@dataclass
class Sequence:
    """An explicit one-shot list. All times are local monotonic seconds."""

    plan: Row
    start: float
    index: int = 0
    previous: float = 0.0
    issued: float = 0.0
    # Active PWM is independent of the immutable route's entry setting
    regulated: int | None = None

    def count(self) -> int:
        if self.regulated is not None:
            return self.regulated
        return int(self.plan["commands"][self.index]["pwm"])

    def change(self, msg: Row, evidence: Evidence) -> float:
        current: int = self.count()
        requested: int = msg.get("requested", current)
        advice: Row = msg.get("regulation", {})
        if (
            type(requested) is not int
            or not regulation.MINIMUM <= requested <= regulation.MAXIMUM
            or abs(requested - current) > regulation.SLEW
            or current != evidence.target
            or advice.get("pwm") != current
            or advice.get("proposed") != requested
        ):
            raise ValueError("Unverified speed proposal")
        if requested != current:
            at: int = msg["decision_ns"]
            if (
                not evidence.confirmed
                or advice.get("confirmed_ns") != evidence.confirmed
                or at - evidence.confirmed < regulation.DWELL_NS
                or advice.get("valid") is not True
                or not regulation.supported(advice.get("optical", {}), at)
            ):
                raise ValueError("Unsupported speed change")
            self.regulated = requested
        return duty(requested)

    def renewal_window(self, event: Row | None) -> float:
        """Return the allowed send-to-write age in seconds for this command."""
        if (
            event is not None
            and self.plan["request"].get("drive")
            and not self.plan["request"]["drive"].get("station")
            and self.previous
            and self.issued
            and event.get("action") == "renew"
            and type(event.get("index")) is int
            and event["index"] == self.index
            # Exclude initial zero, final approach and terminal zero
            and 0 < self.index < len(self.plan["commands"]) - 2
            and not any(k in event for k in ("requested", "withdraw", "failure_kind"))
        ):
            return DRIVE_RENEWAL
        return DISPATCH

    def renew(self, sent: float, now: float, *, event: Row | None = None) -> None:
        if (
            not self.issued < sent <= now
            or now >= sent + self.renewal_window(event)
            # A fresh send cannot revive the previous worker lease if
            # intake itself crossed that deadline
            or (self.issued and now >= self.issued + LEASE)
        ):
            raise ValueError("Stale client renewal")
        self.issued = sent

    def event(
        self, now: float, evidence: Evidence, msg: Row
    ) -> tuple[float | None, float] | None:
        """One fresh decision per write. Silent ticks only check the lease."""
        deadline: float = min(
            self.start + self.plan["seconds"], self.issued + LEASE, now + DISPATCH
        )
        if self.previous:
            deadline = min(deadline, self.previous + LEASE)
        if now >= deadline:
            raise ValueError("Event deadline expired")
        if not msg:
            return None, deadline
        index: int = msg["index"]
        steps: list[Row] = self.plan["commands"]
        if type(index) is not int or not self.index <= index < len(steps):
            raise ValueError("Invalid event index")
        if self.plan["request"].get("drive", {}).get("station"):
            if index == len(steps) - 1:
                if (
                    self.index not in (len(steps) - 3, len(steps) - 2)
                    or msg.get("requested") != 0
                    or not evidence.confirmed
                    or (self.count() and not evidence.polarity_ns)
                    or (not self.count() and not evidence.zero_ns)
                    or msg.get("mission", {}).get("phase") != "verifying rest"
                    or msg.get("mission", {}).get("local") is not True
                ):
                    raise ValueError("Incomplete Station return")
            elif index != self.index and (
                index != self.index + 1
                or msg.get("requested") != steps[index]["pwm"]
                or not evidence.confirmed
                or (not self.count() and not evidence.zero_ns)
                or (self.count() and not evidence.polarity_ns)
            ):
                raise ValueError("Unconfirmed Station transition")
        if index == len(steps) - 1:
            return None
        # Evaluate before advancing so a transition cannot qualify as a hold
        issue_limit: float = self.issued + self.renewal_window(msg)
        if (
            self.plan["request"].get("drive", {}).get("speed_m_s")
            or self.plan["request"].get("drive", {}).get("positioning")
        ) and index == self.index == 2:
            return self.change(msg, evidence), min(deadline, issue_limit)
        if (
            index != self.index
            and self.index == 2
            and self.plan["request"].get("drive", {}).get("positioning")
        ):
            gate: Row = msg.get("gate", {})
            if (
                gate.get("action") != "excite"
                or not evidence.confirmed
                or msg["decision_ns"] - evidence.confirmed < regulation.DWELL_NS
                or index != 3
                or steps[index]["pwm"] == self.count()
            ):
                raise ValueError("Unverified positioning transition")
        if index != self.index:
            # A program can request parking from any confirmed point.
            # Above 114 only the reviewed descending route is eligible.
            descending: bool = bool(
                self.plan["request"].get("visits") and steps[self.index]["pwm"] > 114
            )
            exit_index: int = len(steps) - (4 if descending else 2)
            if (
                index != self.index + 1
                and not (self.index and index == exit_index)
                or not evidence.confirmed
                or (not self.index and not evidence.zero_ns)
            ):
                raise ValueError("Unconfirmed or out of order event")
            self.index = index
            self.regulated = None
        return steps[index]["duty"], min(deadline, issue_limit)

    def proposal(
        self, now: float, evidence: Evidence
    ) -> tuple[float | None, float] | None:
        """Return a write or check-only tick with its deadline, or finish."""
        if self.previous and not 0 <= now - self.previous < LEASE:
            raise ValueError("Writer gap")
        deadline: float = min(
            self.issued + LEASE,
            self.start + self.plan["seconds"] + DISPATCH,
            now + DISPATCH,
        )
        if self.previous:
            deadline = min(deadline, self.previous + LEASE)
        if now >= deadline:
            raise ValueError("Expired operation")
        commands: list[Row] = self.plan["commands"]
        step: Row = commands[self.index]
        # Anchor the whole plan at one epoch. Boundaries never drift with ticks
        due: float = (
            self.start + sum(x["ms"] for x in commands[: self.index + 1]) / 1000
        )
        if now >= due:
            if not evidence.confirmed or (not step["pwm"] and not evidence.zero_ns):
                raise ValueError("No response to preceding setting")
            if now - due >= DISPATCH:
                raise ValueError("Missed visit boundary")
            self.index += 1
            if self.index == len(commands):
                return None
            step = commands[self.index]
            deadline = min(deadline, due + DISPATCH)
            due += step["ms"] / 1000
        elif (
            self.previous
            # Reserve one dispatch interval on each side of the hold
            and due - now <= LEASE - 2 * DISPATCH
            and self.previous + LEASE > due + DISPATCH
        ):
            # A redundant renewal could cross the boundary. Check authority
            # without writing when the last write covers the transition window
            return None, deadline
        return step["duty"], min(deadline, due)
