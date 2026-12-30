################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One resident operation. The installed request owns the itinerary and policy."""

from __future__ import annotations

import hashlib
import time
from collections import deque
from math import isfinite
from pathlib import Path
from statistics import median

from oasis_control.measurement.crossing import Crossing
from oasis_control.measurement.crossing import crossing
from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import positioning
from oasis_control.train import returning
from oasis_control.train import stripe
from oasis_control.train.experiment import LEASE_NS
from oasis_control.train.observations import retain
from oasis_control.train.protection import ElectricalWindow
from oasis_control.train.protection import meter_values
from oasis_control.train.regulation import CIRCUIT
from oasis_control.train.regulation import Regulator
from oasis_control.train.regulation import supported as speed_support
from oasis_control.train.trajectory import Schedule
from oasis_control.train.vision import live
from oasis_control.train.vision import supported


# Integer wall and exposure timestamps are in nanoseconds
NS: int = 10**9
Point = tuple[int, float]


def check_files(root: Path, request: Row) -> None:
    def digest(path: Path) -> str:
        return hashlib.sha256(path.read_bytes()).hexdigest()

    if digest(root / "equipment.json") != request["equipment_sha256"] or any(
        digest(root / "cal" / name) != expected
        for name, expected in request["calibration"].items()
    ):
        raise RuntimeError("Review changed installation or calibration")


def window(policy: Row) -> deque[Point]:
    """Use the same bounded exposure history at origin and final rest."""
    return deque(maxlen=policy["frames"])


def contiguous(stamps: list[int], policy: Row) -> bool:
    """Check direct exposure support independently of what was visible."""
    return bool(
        len(stamps) >= policy["rest_frames"]
        and stamps[-1] - stamps[0] >= policy["rest_s"] * NS
        and all(0 < b - a <= policy["gap_s"] * NS for a, b in zip(stamps, stamps[1:]))
    )


def rest(points: list[Point], policy: Row) -> float | None:
    """Return direct rear position in mm only with continuous support."""
    if not contiguous([stamp for stamp, _ in points], policy):
        return None
    x: list[float] = [v for _, v in points]
    if not all(map(isfinite, x)) or max(x) - min(x) > policy["spread_mm"]:
        return None
    return median(x)


class NoMotion(ValueError):
    """Observed rest throughout a confirmed departure. Never a diagnosis."""

    code: str = "departure_no_motion"
    reason: str = "No motion established at departure"


def stationary_departure(
    rows: list[Row], policy: Row, origin: float, start: int, now: int
) -> bool:
    """Require the entire attempt, including queued exposures, to support rest."""
    points: list[Point] = []
    for row in rows:
        if row["kind"] != "station" or row["ns"] < start:
            continue
        if row.get("rear_m") is None:
            return False
        points.append((row["ns"], row["rear_m"] * 1000))
    return (
        rest(points, policy) is not None
        and points[0][0] - start <= policy["gap_s"] * NS
        and points[-1][0] - points[0][0] > policy["stall_s"] * NS
        and supported(points[-1][0], now, policy)
        and all(abs(x - origin) <= policy["spread_mm"] for _, x in points)
    )


class Operation:
    """Consume one serialized owner reply at a time. Never schedule a write."""

    def __init__(self, request: Row) -> None:
        self.stopped: str = ""
        self.drive: Row = request.get("drive", {})
        self.regulator: Regulator | None = (
            Regulator(self.drive["speed_m_s"]) if "speed_m_s" in self.drive else None
        )
        self.entry: Row = self.drive.get("entry", {})
        self.positioner: Regulator | None = (
            Regulator(self.entry["speed_mm_s"] / 1000)
            if self.entry.get("travel_mm")
            else None
        )
        self.travel: departure.Travel | None = (
            departure.Travel(request["policy"])
            if self.entry or self.drive.get("global_departure")
            else None
        )
        self.fixed: bool = "departure_s" in self.drive
        self.distributed: bool = False
        self.waiting: str = ""
        self.speed_progress: departure.Progress | None = None
        self.route: list[int] = list(request["route"])
        self.visits: list[int] = request.get("visits", [])
        self.schedule: Schedule = Schedule()
        self.steady: int = 0
        self.changed: int = 0
        self.coasting: bool = False
        if self.visits:
            self.route = [self.route[j] for j in self.visits]
        self.continuous: bool = request.get("continuous", False)
        if self.continuous:
            if len(self.route) != 3:
                raise ValueError("Invalid continuous route")
            self.route = [0, self.route[1], self.route[1], 0]
        self.policy: Row = request["policy"]
        self.stripe: stripe.Stream = stripe.Stream(self.policy)
        if self.stripe.enabled and not (
            self.fixed
            and self.drive.get("pwm") == 106
            and not self.regulator
            and not self.visits
            and not self.drive.get("station")
            and "pulse_ms" not in self.drive
        ):
            raise ValueError("Unexpected fixed-drive stripe policy")
        self.legs: list[Row] = request["legs"]
        self.limit: int = (request["seconds"] - 1) * NS
        self.local_rest: float | None = None
        self.local_registration: str | None = None
        self.mission: returning.Return | None = (
            returning.Return(request) if self.drive.get("station") else None
        )
        self.local: bool = "pulse_ms" in self.drive
        if self.local and (
            self.route != [0, self.drive["pwm"], 0]
            or [leg["kind"] for leg in self.legs] != ["origin", "pulse"]
        ):
            raise ValueError("Invalid local itinerary")
        if (
            not self.local
            and not self.mission
            and (
                len(self.legs) != len(self.route) - 1
                or self.legs[0]["kind"] != "origin"
                or self.legs[1]["kind"] != "depart"
                or self.legs[-1]["kind"] != "park"
                or any(
                    l["kind"]
                    not in (
                        "hold",
                        "cross",
                        "flying",
                        "cruise",
                        "observe",
                        "program",
                        "position",
                    )
                    for l in self.legs[2:-1]
                )
            )
        ):
            raise ValueError("Invalid forward itinerary")
        self.breakaway: bool = self.drive.get("breakaway", False)
        self.first_confirmed: int = 0
        self.confirmed_steady: int = 0
        if self.breakaway and (
            not self.entry
            or self.entry["travel_mm"]
            or self.drive["finish"] != "coast"
            or self.visits != [0, 1, 1, 1, 2]
            or self.route != [0, 63, 63, 63, 0]
            or self.legs[2]
            != {"kind": "program", "ms": 400, "plane": 0, "budget_s": 55}
        ):
            raise ValueError("Invalid breakaway itinerary")
        self.index: int = 0
        self.start: int = 0
        self.enter: int = 0
        self.run_ns: int = 0
        self.progress: int = 0
        self.last_frame: int = 0
        self.last_time: int = 0
        self.power_start: int = 0
        # Decision time of verified movement, independent of the cruise clock
        self.departed_ns: int = 0
        self.origin: float = 0
        self.unlocated: deque[int] = deque(maxlen=self.policy["frames"])
        self.clear: bool | None = None
        self.acquiring: bool = False
        self.offscreen: bool = False
        self.local_deadline: int = 0
        self.points: deque[Point] = window(self.policy)
        self.guard: ElectricalWindow = ElectricalWindow(self.policy)
        self.power: deque[tuple[int, float, float]] = self.guard.power
        self.departure: list[Row] = []
        self.motion: Point | None = None
        self.parking: bool = False
        self.before: Point | None = None
        self.before_sequence: int | None = None
        self.occupied_gap: int | None = None
        self.anchor: Row | None = None
        self.last_passage: int = 0
        self.passage_end: int = 0
        self.anchor_after: int = 0
        self.flight_budget: int = (
            next(l["budget_s"] for l in self.legs if l["kind"] == "cruise") * NS
            if self.fixed
            else 0
        )
        self.last_plane: float = 0.0
        self.laps: int = 0
        self.terminal: bool = False
        self.event: Row = {}

    def advance(self, now: int) -> None:
        self.index += 1
        if self.visits:
            if self.visits[self.index] != self.visits[self.index - 1]:
                self.changed = now
            if (
                self.index < len(self.legs)
                and self.legs[self.index]["kind"] == "program"
            ):
                # Preserve continuous stall, motion, crossing and progress history
                if self.legs[self.index - 1]["kind"] != "program":
                    self.enter = self.progress = self.departed_ns
                    self.before = None
                if (
                    self.legs[self.index - 1].get("plane")
                    != self.legs[self.index]["plane"]
                ):
                    self.before = None
                    self.occupied_gap = None
                self.schedule.enter(self.steady, self.legs[self.index]["ms"])
                self.event.update(
                    requested=self.route[self.index],
                    visit=self.index,
                    due_mono_ns=self.schedule.due,
                )
                return
        self.enter = self.progress = now
        if self.index == 1:
            self.power_start = now
        self.unlocated.clear()
        kind: str = self.legs[self.index]["kind"] if self.index < len(self.legs) else ""
        # A camera bracket can span two confirmed settings
        if not self.fixed or kind not in ("hold", "cruise"):
            self.points.clear()
            self.before = None
            self.occupied_gap = None
        # Short steps must not repeatedly reset the visible stall timer
        if not self.drive or kind not in ("hold", "cruise"):
            self.motion = None
        if self.drive and kind == "cruise" and self.departed_ns:
            self.progress = self.departed_ns
            if self.fixed and self.last_passage:
                self.progress = self.last_passage
        self.anchor = None
        self.terminal = self.index == len(self.legs)
        self.event["requested"] = self.route[self.index]

    def step(self, state: Row, now: int, steady_ns: int = 0) -> Row:
        if self.terminal:
            raise ValueError("Terminal request")
        self.event = {}
        try:
            if self.visits:
                if steady_ns <= self.steady:
                    raise ValueError("Missing or reversed program clock")
                self.steady = steady_ns
                self.event["decision_mono_ns"] = steady_ns
            if self.regulator:
                self.event["decision_mono_ns"] = steady_ns
            if self.mission:
                self.event = self.mission.step(state, now, steady_ns)
                self.index = self.mission.index
                self.start = self.mission.start
                self.terminal = self.mission.finished
            elif self.local:
                self.local_step(state, now, steady_ns or time.monotonic_ns())
            else:
                self.update(state, now)
            if (
                (self.regulator or self.positioner)
                and not self.terminal
                and self.index == 2
                and state["index"] == 2
            ):
                self.regulate(state, now, steady_ns)
        except ValueError as error:
            self.terminal = True
            failure: Row = {"index": self.index, "withdraw": str(error)}
            if self.mission:
                failure.update(
                    mission=dict(
                        self.mission.report, phase="withdrawn", reason=str(error)
                    ),
                    decision_mono_ns=steady_ns,
                )
            # Preserve the rejected fit and the actual decision clock.
            # The owner gives withdrawal priority over all other fields.
            if self.regulator:
                failure["fused"] = state.get("fused", {})
            if (self.visits or self.regulator) and steady_ns > 0:
                failure["decision_mono_ns"] = steady_ns
            prediction: Row | None = self.event.get("prediction")
            if prediction and isfinite(prediction["remaining_mm"]):
                failure["prediction"] = prediction
            if isinstance(error, NoMotion):
                failure["failure_kind"] = NoMotion.code
            return failure
        return {"index": self.command_index(), **self.event}

    def local_step(self, s: Row, now: int, steady: int) -> None:
        self.start = self.start or steady
        self.event["decision_mono_ns"] = steady
        if (
            s["phase"] != "run"
            or s["index"] != self.index
            or s["pwm"] != self.route[self.index]
            or s["estop"]
            or s["fault"]
            or s.get("return_requested")
            or s["drive"] != self.drive
            or not self.last_time < steady < self.start + 4 * NS
            or not live(s, now)
        ):
            raise ValueError("Lost local admission")
        self.last_time = steady
        if not self.index and s.get("transition") == "ready":
            if not (
                s["confirmed_ns"]
                and s["programmed"] == 0
                and s["volts"] == 0
                and s["tap_v"] == [0, 0]
                and not s["duty"]
                and 0 <= now - s["zero_ns"] < LEASE_NS
                and s["firmware_direction"] == self.drive["direction"]
            ):
                raise ValueError("No fresh local zero")
            self.index = 1
            self.event.update(
                requested=self.route[1],
                direction=self.drive["direction"],
                selected_ns=s["selected_ns"],
            )
        elif self.index and s["confirmed_ns"]:
            sign: int = -1 if self.drive["direction"] == "reverse" else 1
            if s["programmed"] != sign * self.route[1]:
                raise ValueError("Local timer conflict")

    def regulate(self, state: Row, now: int, steady: int) -> None:
        controller: Regulator | None = self.regulator or self.positioner
        assert controller is not None
        timer: list[int] = state["timer"]
        scan: int = timer[0] * NS + timer[1] * 1000
        # Ramp reference from the measured rolling region at 0.15 m/s²
        reference: float = min(controller.target, 0.33 + 0.15 * (now - self.enter) / NS)
        if self.positioner and self.travel:
            # Avoid a last boost in the final 0.3 m of a positioning coast
            distance: float = (
                self.entry["origin_mm"] + self.entry["travel_mm"]
            ) / 1000 - self.travel.rear
            if self.entry["cut"]:
                reference = min(reference, 0.33 + max(0.0, distance) * 0.4)
        advice: Row = controller.update(
            state.get("fused", {}),
            now,
            steady,
            state["pwm"],
            state["confirmed_ns"],
            state["volts"],
            state["supply_v"],
            scan,
            reference,
        )
        if self.speed_progress:
            self.event["forward_ns"] = self.speed_progress.check(advice, now)
        self.event["regulation"] = advice
        if self.positioner and self.travel:
            gate: Row = positioning.assess(
                self.entry, self.event["travel"], advice, self.travel.start, now
            )
            self.event["gate"] = gate
            if (
                gate["action"] == "excite"
                and state["pwm"] == self.route[self.index + 1]
            ):
                gate.update(action="skip", reason="no distinct excitation edge")
            if gate["action"] != "approach":
                advice.update(proposed=state["pwm"], state=gate["action"])
                if gate["action"] == "excite":
                    self.advance(now)
                else:
                    self.coast(now)
                return
        if state.get("return_requested"):
            advice.update(state="park pending", proposed=state["pwm"])
        if advice["proposed"] != state["pwm"]:
            if self.positioner:
                self.changed = now
            self.route[self.index] = advice["proposed"]
            self.event["requested"] = advice["proposed"]

    def coast(self, now: int) -> None:
        self.coasting = True
        self.index = len(self.legs) - 1
        self.advance(now)

    def command_index(self) -> int:
        # Departure and return can share a single confirmed electrical visit
        if self.visits:
            return self.visits[self.index]
        return self.index - int(self.continuous and self.index >= 2)

    def electrical(self, stamp: int, values: list[float]) -> None:
        self.guard.observe(stamp, values)

    def break_support(self, now: int, *, outage: bool = True) -> None:
        """Discard correspondence without buying time or inferring a lap."""
        if self.before or (
            outage
            and self.anchor
            and now - self.last_passage >= self.policy["min_lap_s"] * NS
        ):
            self.anchor = None
        if outage:
            self.unlocated.clear()
        self.points.clear()
        self.motion = self.before = None
        self.occupied_gap = None
        self.parking = False

    def cruise_gap(self, row: Row) -> bool:
        """Keep only a crossing bracket through one occupied, registered image."""
        sequence: int | None = row.get("sequence")
        direct: bool = row.get("rear_m") is not None
        if self.occupied_gap is None and direct:
            return False
        if (
            self.before is None
            or self.before_sequence is None
            or type(sequence) is not int
            or row.get("pipeline_valid") is not True
            or row.get("clear") is not False
            or row["ns"] - self.before[0] > self.policy["gap_s"] * NS
        ):
            self.break_support(row["ns"], outage=False)
            return False
        if (
            not direct
            and self.occupied_gap is None
            and sequence == self.before_sequence + 1
            and row.get("quality") == "missing"
        ):
            # No position, fit, progress or lap can come from this image
            self.occupied_gap = sequence
            self.points.clear()
            self.motion = None
            return True
        if (
            not direct
            or self.occupied_gap is None
            or sequence != self.occupied_gap + 1
            or row["rear_m"] * 1000
            >= self.policy["plane_mm"] - self.policy["spread_mm"]
        ):
            self.break_support(row["ns"], outage=False)
        return False

    def observations(self, s: Row, now: int) -> list[Row]:
        """Quarantine an invalid batch, including any partial bracket."""
        frames: list[Row] = []
        usable: bool = live(s, now)
        for row in s["inputs"]:
            if row["kind"] == "camera_fault":
                usable = False
            if row["kind"] != "station":
                continue
            t: int = row.get("ns", 0)
            if type(t) is not int or not self.last_frame < t <= now:
                usable = False
                continue
            if self.last_frame and t - self.last_frame > self.policy["gap_s"] * NS:
                self.break_support(t)
            self.last_frame = t
            row = self.stripe.read(row, now)
            x: float | None = row.get("rear_m")
            if (
                self.drive
                and self.index <= 1
                and (
                    row.get("pipeline_valid") is not True
                    or type(row.get("clear")) is not bool
                    or (row["clear"] and x is not None)
                )
            ):
                usable = False
            if row.get("pipeline_valid") is False or (
                x is not None and (type(x) not in (float, int) or not isfinite(x))
            ):
                usable = False
            frames.append(row)
        if not usable:
            self.break_support(now)
            if self.legs[self.index]["kind"] == "depart":
                self.departure.clear()
            return []
        if self.legs[self.index]["kind"] == "depart" and not self.acquiring:
            self.departure.extend(r for r in frames if r["ns"] >= self.enter)
        return frames

    def observe_start(self, row: Row, powered: bool) -> None:
        """Allow one clear interval at departure speed before local tracking."""
        t: int = row["ns"]
        clear: bool = row["clear"]
        if row.get("rear_m") is not None or clear != self.clear:
            self.unlocated.clear()
        self.clear = clear
        if row.get("rear_m") is None:
            self.unlocated.append(t)
            retain(self.unlocated, self.policy)
        if not powered:
            return
        if (
            not self.offscreen
            and clear
            and contiguous(list(self.unlocated), self.policy)
        ):
            # Partial exit at launch. Clearance cannot supply a motion fix
            self.offscreen = True
            self.local_deadline = 0
        if self.offscreen and not clear and not self.local_deadline:
            # The first occupied exposure starts the local clock. Further
            # losses of the marker cannot renew either deadline
            self.local_deadline = t + round(self.legs[1]["budget_s"] * NS)

    def update(self, s: Row, now: int) -> None:
        i: int = self.index
        leg: Row = self.legs[i]
        kind: str = leg["kind"]
        p: Row = self.policy
        if (
            self.drive
            and kind == "cruise"
            and self.drive["seconds"]
            and (now - self.enter >= self.drive["seconds"] * NS)
        ):
            if not self.regulator:
                s = dict(s, return_requested=True)
        if not self.start:
            self.start = self.enter = self.progress = now
            if "client_run_ns" in s:
                sent: int = s["client_run_ns"]
                if type(sent) is not int or not 0 < sent <= now:
                    raise ValueError("Invalid request time")
                self.run_ns = sent
        if (
            s["phase"] != "run"
            or s["index"] != self.command_index()
            or s["pwm"] != self.route[i]
            or s["estop"]
            or s["fault"]
        ):
            raise ValueError("Lost owner")
        budget: float = self.drive["acquire_s"] if self.acquiring else leg["budget_s"]
        if self.fixed and kind in ("hold", "cruise") and self.departed_ns:
            if now - (self.last_passage or self.departed_ns) >= self.flight_budget:
                raise ValueError(
                    "Progress or exposure deadline, no supported Station passage"
                )
        if (
            now <= self.last_time
            or now - self.start >= self.limit
            or now - self.progress >= budget * NS
            or (self.acquiring and self.local_deadline and now >= self.local_deadline)
        ):
            if self.fixed and self.waiting:
                raise ValueError(f"{kind} deadline: {self.waiting}")
            raise ValueError(
                f"Progress or exposure deadline, leg {kind}, progress {(now - self.progress) / NS:.4f}/{budget} s, session {(now - self.start) / NS:.4f}/{self.limit / NS} s, local deadline {self.local_deadline} ns"
            )
        self.waiting = ""
        if self.fixed and not i:
            self.waiting = "Need fresh Station origin frames"
        if self.travel and not self.fixed and s.get("return_requested"):
            raise ValueError("T0 experiment interrupted by return request")
        if s.get("return_requested") and kind == "origin":
            raise ValueError("Return requested before departure")
        self.last_time = now
        confirmed: int = s["confirmed_ns"]
        # The owner can acquire and confirm zero before the first reply
        # arrives. Only the initial, unpowered leg permits that ordering.
        # Never advance on this early scan alone or shorten the hold
        lower: int = self.power_start if self.continuous and i == 2 else self.enter
        if self.visits and i:
            lower = self.changed
        if i == 0 and self.run_ns and self.route[i] == 0:
            lower = self.run_ns + 1
        if confirmed and (
            type(confirmed) is not int
            or s["programmed"] != self.route[i]
            or not lower <= confirmed <= now
        ):
            raise ValueError("Timer conflict")
        if self.fixed and kind == "cruise":
            self.anchor_after = max(
                self.enter + round(p["ignore_s"] * NS),
                (confirmed or now) + round(p["settle_s"] * NS),
            )
        # Electrical evidence always reaches its own protection checks
        for row in s["inputs"]:
            if row["kind"] == "raw" and i and row["ns"] > self.power_start:
                self.electrical(row["ns"], meter_values(row))

        if (
            self.regulator
            and kind in ("origin", "depart")
            and not speed_support(s.get("fused", {}), now)
        ):
            if i:
                raise ValueError("Lost departure velocity support")
            self.points.clear()
            self.unlocated.clear()
            return
        if (
            self.regulator
            and kind == "cruise"
            and not s.get("return_requested")
            and self.drive["seconds"]
            and now - self.enter >= self.drive["seconds"] * NS
        ):
            self.coast(now)
            return
        frames: list[Row] = self.observations(s, now)
        # An unavailable view can never authorize a start
        if not i and not live(s, now):
            return
        if not i and not supported(s["view"]["ns"], now, p):
            zero: int = s.get("zero_ns", 0)
            channel: Row = s.get("stop_channel") or {}
            if not (
                i == 0
                and self.route[i] == 0
                and s.get("resident")
                and s.get("supervision") == "dualsense"
                and channel.get("session") == s.get("session")
                and s.get("session")
                and s.get("autonomous")
                and s.get("endpoint")
                and s.get("manual_owner") == ""
                and s.get("duty") == s.get("volts") == 0
                and s.get("tap_v") == [0, 0]
                and confirmed
                and type(zero) is int
                and self.enter < zero <= now
                and confirmed <= zero
                and now - zero < LEASE_NS
            ):
                raise ValueError("Lost owner")
            self.points.clear()
            self.unlocated.clear()
            self.event["origin_expired_ns"] = now - s["view"]["ns"]
            return

        if self.fixed and kind == "depart":
            self.waiting = (
                "Need three post-confirmation Station fixes and >10 mm forward travel"
                if confirmed
                else "Awaiting firmware confirmation at PWM 63"
            )
        if self.travel and i and not self.fixed:
            if not live(s, now):
                raise ValueError("Lost Station observer during T0 operation")
            self.event["travel"] = self.travel.update(
                s,
                now,
                (confirmed or now) if i == 1 else self.power_start,
                i == 1 and not self.departed_ns,
            )
        for r in frames:
            t: int = r["ns"]
            tracking: bool = self.fixed and kind in ("depart", "hold", "cruise")
            if i and t < (self.power_start if tracking else self.enter):
                continue
            if self.fixed and i == 1 and (not confirmed or t < confirmed):
                continue
            if self.points and t - self.points[-1][0] > p["gap_s"] * NS:
                self.break_support(t)
            if self.drive and (not i or self.acquiring):
                self.observe_start(r, bool(i))
                if (
                    self.acquiring
                    and self.local_deadline
                    and now >= self.local_deadline
                ):
                    raise ValueError("Progress or exposure deadline")
            if self.drive and (tracking or kind == "cruise") and self.cruise_gap(r):
                continue
            if r.get("rear_m") is None:
                self.break_support(t, outage=False)
                continue
            x: float = r["rear_m"] * 1000
            if (
                self.last_passage
                and x > self.last_plane + p["spread_mm"]
                and t - (self.passage_end or self.last_passage) < p["min_lap_s"] * NS
            ):
                raise ValueError("Unexpected early return")
            if (
                kind == "park"
                and not self.parking
                and t >= self.enter + p["ignore_s"] * NS
            ):
                if x < p["entry_mm"]:
                    continue
                self.points.clear()
                self.motion = None
                self.parking = True
            if self.acquiring and (not confirmed or t < confirmed):
                continue
            self.points.append((t, x))
            retain(self.points, self.policy)
            if not i:
                continue
            if self.motion is None or x < self.motion[1] - p["advance_mm"]:
                self.motion = (t, x)
            elif t - self.motion[0] > p["stall_s"] * NS:
                if (
                    kind == "depart"
                    and not self.travel
                    and not self.acquiring
                    and confirmed
                    and stationary_departure(
                        self.departure, p, self.origin, self.enter, now
                    )
                ):
                    raise NoMotion(NoMotion.reason)
                raise ValueError("Visible stall or reversal")
            if tracking and supported(t, now, p):
                if self.passage(t, x, now, leg, r):
                    self.advance(now)
                    return
            if (
                kind == "depart"
                and not self.travel
                and confirmed
                and t >= confirmed
                and len(self.points) >= 3
                and (self.points[0][1] if self.acquiring else self.origin) - x
                > p["depart_mm"]
                and t == self.last_frame
                and self.departure_supported(now, t, x)
            ):
                self.event["motion"] = [t, x]
                self.departed_ns = now
                self.acquiring = False
                if self.drive and s.get("return_requested"):
                    self.index = len(self.legs) - 2
                self.advance(now)
                return
            if tracking:
                continue
            if kind == "program":
                # An observed passage is independent of PWM settling. Reject
                # old brackets as position triggers and never predict a hit.
                if t >= self.enter + p["ignore_s"] * NS and supported(t, now, p):
                    self.passage(t, x, now, leg, r)
                continue
            # A supported crossing is spatial. PWM changes must not erase
            # a bracket or restart the clock during velocity regulation
            if self.regulator and kind == "cruise":
                if (
                    self.first_partial() or t >= self.enter + p["ignore_s"] * NS
                ) and supported(t, now, p):
                    if self.passage(t, x, now, leg, r) and not s.get(
                        "return_requested"
                    ):
                        self.coast(now)
                        return
                continue
            if not confirmed or t < max(
                self.enter + p["ignore_s"] * NS, confirmed + p["settle_s"] * NS
            ):
                continue
            if kind in ("cross", "flying", "cruise", "observe") and self.passage(
                t, x, now, leg, r
            ):
                if s.get("return_requested") and not self.returning():
                    self.index = len(self.legs) - 2
                self.advance(now)
                return

        if self.fixed and self.travel and kind == "depart":
            if not confirmed:
                return
            try:
                self.event["travel"] = self.travel.update(s, now, confirmed, True)
            except departure.Waiting as error:
                self.waiting = str(error)
                return
            self.waiting = (
                "Need three same-camera fixes and forward travel beyond uncertainty"
            )
        if self.travel and kind == "depart":
            measured: list[Row] = self.event["travel"].get("measured", [])
            if confirmed and measured and not self.departed_ns:
                self.event["motion"] = [
                    measured[0]["last"][0],
                    measured[0]["advance_m"] * 1000,
                ]
                self.departed_ns = now
                if self.breakaway:
                    self.breakaway_step(now, confirmed)
                    return
                if self.fixed:
                    self.travel = None
                    if s.get("return_requested"):
                        self.index = len(self.legs) - 2
                elif self.regulator:
                    # Three same-camera samples qualify motion. Retain a
                    # separate fused progress clock throughout regulation.
                    self.speed_progress = departure.Progress(self.travel.rear, now)
                    self.travel = None
                self.advance(now)
            elif self.breakaway:
                self.breakaway_step(now, confirmed)
            return
        if self.travel and kind == "origin":
            if (
                not confirmed
                or not self.enter < s["zero_ns"] <= now
                or now - s["zero_ns"] >= LEASE_NS
                or s.get("tap_v") != [0, 0]
                or s.get("volts") != 0
                or s.get("duty") != 0
                or now - self.enter < leg["hold_s"] * NS
            ):
                return
            # An occupied Station view must agree with a continuous local
            # rest window. A clear view supplies no position
            if s["view"].get("clear") is True:
                if not contiguous(list(self.unlocated), p):
                    return
            elif rest(list(self.points), p) is None:
                return
            try:
                proof: Row = departure.origin(
                    s, now, self.entry.get("origin_mm"), self.enter
                )
            except ValueError as error:
                self.event["waiting"] = str(error)
                return
            self.travel.begin(proof, now)
            self.event["global_origin"] = proof
            self.advance(now)
            return
        if kind == "program":
            self.program_step(s, now, leg, confirmed)
            return
        if (
            s.get("return_requested")
            and kind in ("hold", "cross", "flying", "cruise", "observe")
            and confirmed
        ):
            # Return from a resolved passage or while still accelerating.
            # During a passage avoid changing speed in the braking window.
            if kind == "hold" or (
                self.event.get("crossing") and not self.event.get("progress_only")
            ):
                if not self.returning():
                    self.index = len(self.legs) - 2
                self.advance(now)
                return

        # Only a new supported approach can trigger a cut. Silence
        # must never turn a previously safe fit into a late-frame trip
        if self.parking and frames:
            t, x = self.points[-1]
            if not confirmed or t < confirmed + p["settle_s"] * NS:
                raise ValueError("Unconfirmed approach")
            if self.brake(now, t, x):
                self.advance(now)
            return
        if kind == "origin":
            if s.get("transition", "ready") != "ready":
                return
            origin: float | None = rest(list(self.points), p)
            located: bool = origin is not None and (
                (bool(self.drive) and not self.visits)
                or p["origin_mm"][0] <= origin <= p["origin_mm"][1]
            )
            unseen: bool = (
                bool(self.drive)
                and not self.visits
                and contiguous(list(self.unlocated), p)
            )
            if self.fixed:
                self.waiting = (
                    "Need continuous Station rest or consistent field"
                    if not (located or unseen)
                    else "Awaiting verified zero hold"
                )
            if (
                (located or unseen)
                and confirmed
                and s["zero_ns"]
                and (not self.run_ns or self.enter < s["zero_ns"] <= now)
                and now - self.enter >= leg["hold_s"] * NS
                and supported(
                    self.points[-1][0] if located else self.unlocated[-1], now, p
                )
            ):
                if self.fixed and (
                    unseen or (origin is not None and origin < p["origin_mm"][0])
                ):
                    if (
                        not self.enter < s["zero_ns"] <= now
                        or now - s["zero_ns"] >= LEASE_NS
                        or s.get("tap_v") != [0, 0]
                        or s.get("volts") != 0
                        or s.get("duty") != 0
                    ):
                        return
                    try:
                        travel: departure.Travel = departure.Travel.from_rest(
                            p,
                            self.drive.get("direction", "forward"),
                            s,
                            now,
                            self.enter,
                            s.get("selection_origin"),
                        )
                    except ValueError as error:
                        self.waiting = str(error)
                        return
                    self.travel = travel
                    self.distributed = True
                    self.event["global_origin"] = travel.start
                    self.advance(now)
                    return
                if origin is not None:
                    self.origin = origin
                    self.event["origin_mm"] = origin
                if unseen or (self.drive and self.origin < p["origin_mm"][0]):
                    self.acquiring = True
                    self.offscreen = self.clear is True
                    if not self.offscreen:
                        self.local_deadline = now + round(self.legs[1]["budget_s"] * NS)
                    self.event.update(acquiring=True, clear=self.clear)
                self.advance(now)
        elif kind == "hold" and confirmed and now - confirmed >= leg["hold_s"] * NS:
            self.advance(now)

    def breakaway_step(self, now: int, confirmed: int) -> None:
        """Stay on the original departure deadline until both tests pass."""
        if self.first_confirmed and confirmed != self.first_confirmed:
            raise ValueError("Changed breakaway confirmation")
        if not confirmed:
            return
        if not self.first_confirmed:
            self.first_confirmed = confirmed
            self.confirmed_steady = self.steady
        # Do not convert firmware wall time to a monotonic epoch. Waiting
        # from the first observed confirmation also covers a wall clock step
        elapsed: int = min(now - confirmed, self.steady - self.confirmed_steady)
        self.event["breakaway"] = {
            "confirmed_ns": confirmed,
            "first_seen_mono_ns": self.confirmed_steady,
            "motion_ns": self.departed_ns,
            "elapsed_ns": elapsed,
        }
        if self.departed_ns and elapsed >= self.legs[2]["ms"] * 1_000_000:
            self.coast(now)

    def program_step(self, s: Row, now: int, leg: Row, confirmed: int) -> None:
        hit: Row = self.event.get("crossing", {})
        final: bool = self.legs[self.index + 1]["kind"] != "program"
        park: bool = bool(s.get("return_requested"))
        coast: bool = final and self.drive["finish"] == "coast"
        if park:
            if not hit or not confirmed:
                return
        else:
            # Both bracket endpoints must be after the minimum dwell
            fresh: bool = bool(
                hit
                and hit["samples"][0][0]
                >= max(confirmed, now - (self.steady - self.schedule.due))
            )
            if not self.schedule.ready(
                self.steady,
                bool(confirmed),
                bool(leg["plane"]) or (final and not coast),
                fresh,
            ):
                return
            if not final:
                self.advance(now)
                return
            if coast:
                self.coast(now)
                return
        # At high speed use the original two descending crossing legs
        self.index = len(self.legs) - (4 if self.route[self.index] > 114 else 2)
        self.advance(now)

    def departure_supported(self, now: int, t: int, x: float) -> bool:
        # Require measured advance without counting predicted travel.
        # Perturb both secant endpoints by the registration allowance
        # and carry that speed sensitivity through the decision delay
        a, y = self.points[0]
        p: Row = self.policy
        delay: float = (now - t) / NS
        radius: float = 2 * p["spread_mm"] * (now - t) / (t - a)
        return bool(
            delay < p["stall_s"]
            and self.points[-3][1] - x > p["advance_mm"]
            and y - x > max(2 * p["spread_mm"], radius)
        )

    def returning(self) -> bool:
        """At cruise and on its descending stages, follow the normal return."""
        if self.visits:
            return self.legs[self.index]["kind"] == "cross"
        if self.regulator:
            return self.index >= 2
        return bool(self.drive and self.index >= self.route.index(self.drive["pwm"]))

    def first_partial(self) -> bool:
        """A forward T0 wrap can reach Station before a full circuit.

        Limit this to the first direct bracket near J0 through J3 after
        verified global departure. Never restore it after losing an anchor.
        """
        return bool(
            self.speed_progress
            and not self.last_passage
            and not self.anchor
            and CIRCUIT <= self.speed_progress.rear <= CIRCUIT + 0.384
        )

    def passage(self, t: int, x: float, now: int, leg: Row, row: Row) -> bool:
        p: Row = self.policy
        plane: float = leg.get("plane") or p["plane_mm"]
        if x > plane + p["spread_mm"]:
            self.before = (t, x)
            self.before_sequence = (
                row["sequence"]
                if type(row.get("sequence")) is int
                and row.get("pipeline_valid") is True
                and row.get("clear") is False
                else None
            )
        if not self.before or x >= plane - p["spread_mm"]:
            return False
        a, y = self.before
        missing: int | None = self.occupied_gap
        self.occupied_gap = None
        self.before = None
        c: Crossing | None = crossing((0, y - plane), ((t - a) / NS, x - plane))
        if c is None or t - a > p["gap_s"] * NS:
            self.anchor = None
            return False
        center: int = a + round(c.stamp * NS)
        radius: int = round(c.radius * NS + 0.5)
        hit: Row = {
            "ns": center,
            "bounds_ns": [a - radius, t + radius],
            "samples": [[a, y], [t, x]],
        }
        if missing is not None:
            hit["occupied_without_fix"] = missing
        # Delivery time cannot create elapsed travel or buy a later
        # progress deadline. Allow for the full bracket on both laps
        earliest: int = a - radius
        # A first circuit includes the ramp. The first cruise crossing
        # establishes an anchor only. Never include ramp time in a lap.
        previous: int = self.enter
        if self.drive and leg["kind"] == "cruise" and self.departed_ns:
            previous = self.departed_ns
        if self.anchor:
            previous = self.anchor["bounds_ns"][1]
        if self.fixed and self.passage_end:
            previous = self.passage_end
        minimum: float = p["min_lap_s"] * NS
        first: bool = (
            self.fixed
            and not self.last_passage
            and (self.distributed or leg["kind"] in ("depart", "hold"))
        )
        if earliest - previous < minimum:
            if not first and (
                leg["kind"] != "cruise"
                or earliest <= previous
                or not self.first_partial()
            ):
                raise ValueError("Ambiguous early passage")
            hit["partial"] = True
        if now - earliest >= minimum:
            self.anchor = None
            return False
        self.last_passage = earliest
        self.last_plane = plane
        self.event["crossing"] = hit
        if self.fixed:
            self.passage_end = hit["bounds_ns"][1]
            if leg["kind"] == "cruise":
                self.progress = earliest
            if leg["kind"] in ("depart", "hold") or (
                leg["kind"] == "cruise" and a < self.anchor_after
            ):
                # This is observed progress, never a lap or a return gate
                self.event["progress_only"] = True
                return False
        if leg["kind"] == "cross":
            return True
        if leg["kind"] == "observe" and not leg["count"]:
            return True
        if self.anchor is not None:
            if center - self.anchor["ns"] <= p["min_lap_s"] * NS:
                raise ValueError("Ambiguous crossing")
            self.laps += 1
            self.event["lap"] = {
                "number": self.laps,
                "duration_ns": center - self.anchor["ns"],
                "upper_ns": hit["bounds_ns"][1] - self.anchor["bounds_ns"][0],
            }
        self.anchor = hit
        self.progress = earliest
        if leg["kind"] in ("cruise", "program") and "count" not in leg:
            return False
        return self.laps >= leg["count"]

    def brake(self, now: int, t: int, x: float) -> bool:
        p: Row = self.policy
        points: list[Point] = list(self.points)[-p["fit"] :]
        if len(points) < 2:
            return False
        seconds: list[float] = [(k - t) / NS for k, _ in points]
        mean: float = sum(seconds) / len(seconds)
        # Signed linear fit weights in inverse seconds for decreasing rear
        weights: list[float] = [
            (mean - z) / sum((q - mean) ** 2 for q in seconds) for z in seconds
        ]
        speed: float = sum(w * y for w, (_, y) in zip(weights, points))
        if speed <= p["spread_mm"] * sum(map(abs, weights)):
            raise ValueError("Non-forward approach")
        age: float = (now - t) / NS
        horizon: float = age + p["dispatch_s"]
        late: float = age + max(p["dispatch_s"], p["late_s"])
        # Joint sensitivity of endpoint minus fitted speed times horizon
        radius: float = p["spread_mm"] * sum(
            abs((j == len(points) - 1) - w * late) for j, w in enumerate(weights)
        )
        travel: list[float] = p["travel_mm"]
        projected: float = x - speed * horizon - sum(travel) / 2
        remaining: float = x - speed * late - max(travel) - radius - p["park_mm"][0]
        self.event["prediction"] = {
            "remaining_mm": remaining,
            "ns": t,
            "speed_mm_s": speed,
            "rear_mm": x,
            "projected_mm": projected,
            "age_s": age,
            "sensitivity_mm": radius,
            "travel_mm": travel,
            "observations": len(points),
        }
        if not isfinite(remaining) or remaining < 0:
            raise ValueError("Late approach")
        if len(points) < 3 and projected > p["plane_mm"]:
            return False
        return bool(projected <= p["plane_mm"] + speed * p["half_frame_s"])
