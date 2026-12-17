################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One forward checkerboard clearance. No ROS, motor or GPIO access."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from oasis_control.traction.control import Operation
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.traction.output import MOTOR_EPSILON
from oasis_control.train import topics
from oasis_control.train.falcon import FalconArcReturn
from oasis_control.train.flying import Flying
from oasis_control.train.initialization import SETTLE_SECONDS
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.mission import StationMission
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import Placement
from oasis_control.train.placement import obsolete_exposure
from oasis_control.train.record import Record
from oasis_control.train.recovery import Pickup
from oasis_control.train.recovery import ScanPairs
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import STOP_NS as WAIT_REST_NS
from oasis_control.train.reposition import RoundTrip


# Fixed positive target in V, below the provisional 3 V software ceiling
TARGET: float = 2.2
# Movement budget in ns, including the 1 V/s ramp
MOVE_NS: int = 4_000_000_000
# Allow 60 ms for one ramp tick plus scheduling when checking the 1 V/s slew
RAMP_MARGIN: float = 0.06
# Provisional measured V envelope, including feedback uncertainty
MEASURED_LIMIT: float = 3.0
# Reserve scheduling and transport margin while moving. Both roles
# still validate every observation before renewal. R60 had a valid
# driver tick at +76 ms before a 140 ms scheduling gap.
PERMIT_RENEW_NS: int = 50_000_000
DRIVE_RENEW_NS: int = 65_000_000
RENEW_NS: int = 80_000_000
# Bound positioning and standby separately to five minutes each
WAIT_NS: int = 300_000_000_000
REQUIRED: tuple[str, ...] = (
    topics.STATUS,
    topics.INPUT,
    topics.CHECKERBOARD,
    topics.ADC,
    topics.CONDUCTOR,
    *topics.METERS,
)
COMMAND: str = "/oasis/station/traction_command"


@dataclass(frozen=True)
class Request:
    operation: Operation
    token: str
    voltage: float = 0.0


class Evidence:
    """Each process checks original sensor reports against its own clock."""

    def __init__(self, *, optional_pad: bool = False) -> None:
        self.optional_pad = optional_pad
        self.required = tuple(
            k for k in REQUIRED if k != topics.INPUT or not optional_pad
        )
        self.deadlines: dict[str, int] = {}
        self.stamps: dict[str, int] = {}
        self.writers: dict[str, str] = {}
        self.board: Placement = Placement()
        self.visible: bool = True
        self.address: str = ""
        self.button: bool = False
        self.clear: bool = False
        self.faults: tuple[int, int] | None = None
        self.status: dict[str, Any] = {}
        self.paired_until: int = 0
        self.scans = ScanPairs[int]()

    def observe(self, rec: Record, now: int, *, covered: bool = False) -> str:
        topic: str = rec.topic
        data: dict[str, Any] = rec.message
        source: int = rec.source_ns or 0
        header: dict[str, int] = data.get("header", {}).get("stamp", {})
        stamp: int = (
            header.get("sec", 0) * 10**9 + header.get("nanosec", 0)
            if topic != topics.CHECKERBOARD
            else source
        )
        if (
            topic == topics.CHECKERBOARD
            and rec.publisher
            and self.writers.get(topic, rec.publisher) == rec.publisher
            and obsolete_exposure(stamp, self.stamps.get(topic, 0), rec.received_ns)
        ):
            return ""
        age: int = rec.received_ns - min(source, stamp)
        if (
            not rec.publisher
            or self.writers.setdefault(topic, rec.publisher) != rec.publisher
            or max(source, stamp) > rec.received_ns
            or age >= FRESH_NS
            or stamp <= self.stamps.get(topic, 0)
        ):
            return "invalid_time_or_source:" + topic
        previous: int = self.deadlines.get(topic, now + 1)
        if (
            topic != topics.CHECKERBOARD
            and now >= previous
            and not (covered and topic in (*topics.METERS, topics.ADC))
        ):
            # A local meter, ADC or conductor report can be in the FIFO when the
            # callback runs. Require proof of delivery before the preceding
            # scan expired on both clocks. The current scan must still be
            # fresh at dispatch and tick. No backdating or extra lease time.
            arrival: int = rec.dds_received_ns or 0
            if (
                topic not in (*topics.METERS, topics.CONDUCTOR, topics.ADC)
                or not stamp <= source <= arrival <= rec.received_ns
                or arrival - self.stamps[topic] >= FRESH_NS
                or now - (rec.received_ns - arrival) >= previous
            ):
                return "gap:" + topic
        self.deadlines[topic] = now + FRESH_NS - age
        self.stamps[topic] = stamp
        if topic == topics.STATUS:
            self.status = data
            if not data["enabled"] or not data["epoch"]:
                return "disabled"
            if data["estop"] or data["driver_fault"] or not data["feedback_fresh"]:
                return "estop" if data["estop"] else "fault_or_stale_feedback"
            if not all(
                math.isfinite(data[k])
                for k in (
                    "requested_voltage",
                    "limited_voltage",
                    "ramped_voltage",
                    "duty_cycle",
                    "measured_voltage",
                )
            ):
                return "invalid_feedback"
        elif topic == topics.CHECKERBOARD:
            self.visible = data["data"]
            self.board.observe(
                self.visible, source, rec.publisher.encode(), now, rec.received_ns
            )
        elif topic == topics.INPUT:
            buttons: dict[str, bool] = {
                b["name"]: bool(b["pressed"]) for b in data["digital_buttons"]
            }
            axes: dict[str, float] = {
                a["name"]: a["magnitude"] for a in data["analog_buttons"]
            }
            sticks: list[float] = [s["y"] for s in data["analog_sticks"]]
            if (
                not data["address"]
                or (self.address and self.address != data["address"])
                or not {"a", "b", "x", "y", "start", "back"} <= buttons.keys()
                or not {"lefttrigger", "righttrigger"} <= axes.keys()
                or len(sticks) != 2
                or not all(math.isfinite(x) for x in [*axes.values(), *sticks])
            ):
                return "controller_shape"
            self.address = data["address"]
            self.button = buttons.pop("a")
            self.clear = not any(buttons.values()) and all(
                abs(x) <= MOTOR_EPSILON for x in [*axes.values(), *sticks]
            )
            if buttons["b"]:
                return "operator_estop"
        elif topic == topics.CONDUCTOR:
            faults: tuple[int, int] = (data["motor_ff1_count"], data["motor_ff2_count"])
            if self.faults is not None and self.faults != faults:
                return "driver_fault_count"
            self.faults = faults
            if not math.isfinite(data["motor_voltage"]) or not math.isfinite(
                data["duty_cycle"]
            ):
                return "invalid_conductor"
        elif topic == topics.ADC:
            taps: list[dict[str, Any]] = [
                a for a in data["readings"] if a["analog_pin"] in (3, 4)
            ]
            if (
                len(taps) != 2
                or {a["analog_pin"] for a in taps} != {3, 4}
                or not all(
                    0 <= a["analog_value"] < 1 and 0 < a["reference_voltage"] < math.inf
                    for a in taps
                )
            ):
                return "invalid_adc"
        elif topic in topics.METERS:
            if (
                data["status"]
                or data["overcurrent"]
                or data["current"] < 0
                or not all(
                    math.isfinite(data[k]) for k in ("current", "voltage", "power")
                )
            ):
                return "invalid_meter:" + topic
            # Use each half's original expiry. A leading newer scan
            # cannot displace or extend the last completed pair.
            pair = self.scans.add(topic, stamp, self.deadlines[topic])
            if pair is not None:
                self.paired_until = min(pair)
        return ""

    def missing(self, now: int) -> str:
        for topic in self.required:
            if now >= self.deadlines.get(topic, 0):
                return "stale:" + topic
        return "unpaired_meters" if now >= self.paired_until else ""


class Clearance:
    """One role, one explicit approval, one epoch. Terminal states never rearm."""

    def __init__(
        self,
        supervising: bool,
        driver: str,
        supervisor: str,
        now: int,
        plan: RoundTrip | None = None,
        *,
        pickup: Pickup | None = None,
        reseat_mm: float | None = None,
        optional_pad: bool = False,
    ) -> None:
        if driver == supervisor or any(
            len(g) != 32 or not int(g, 16) or g != format(int(g, 16), "032x")
            for g in (driver, supervisor)
        ):
            raise ValueError("Expected two distinct Fast DDS writer identities")
        self.pickup = pickup
        self.reseat_mm = reseat_mm
        self.plan: RoundTrip | None = plan
        self.supervising: bool = supervising
        self.driver: str = driver
        self.supervisor: str = supervisor
        self.inputs: Evidence = Evidence(optional_pad=optional_pad)
        self.epoch: str = ""
        self.session: str = ""
        self.reason: str = ""
        self.deadline: int = now + WAIT_NS
        self.renew: int = 0
        self.acquiring: bool = False
        self.acquire_by: int = 0
        self.since: int = 0
        self.ready: int = 0
        self.pressed: bool = False
        self.released: bool = False
        self.confirmed: int = 0
        self.start: int = 0
        self.running: bool = False
        self.stopped: bool = False

    def stop(self, reason: str) -> None:
        self.reason = self.reason or reason

    def _waiting_at_rest(self, now: int) -> bool:
        # No grace for a late stop acknowledgment, unexpected output,
        # takeover or a changing controller lease. At settled zero, only
        # the optical rest window needs to be rebuilt.
        p = self.plan
        s = self.inputs.status
        if not (
            p
            and p.hold
            and p.zero
            and not p.vote
            and s
            and not any(
                s[k]
                for k in (
                    "requested_voltage",
                    "ramped_voltage",
                    "limited_voltage",
                    "duty_cycle",
                )
            )
            and abs(s["measured_voltage"]) <= ZERO_VOLTS
        ):
            return False
        if (
            now >= p.view.until
            or now >= self.inputs.deadlines.get(topics.CHECKERBOARD, 0)
            or (hasattr(p, "fresh_until") and not p.forward and now >= p.fresh_until)
        ):
            p.view.window.clear()
            p.view.waiting = True
            p.rest = 0
            p.until = now + WAIT_REST_NS
            return True
        p.view.waiting = False
        return False

    def _at_zero(self, now: int) -> bool:
        s = self.inputs.status
        return bool(
            self.plan
            and self.plan.batch
            and not self.start
            and s
            and not s["duty_cycle"]
            and not s["requested_voltage"]
            and not s["ramped_voltage"]
            and abs(s["measured_voltage"]) <= ZERO_VOLTS
            and all(
                now < self.inputs.deadlines.get(k, 0)
                for k in self.inputs.required
                if k not in (*topics.METERS, topics.ADC, topics.CHECKERBOARD)
            )
        )

    def _coverage(self, now: int) -> str:
        if self.start and isinstance(self.plan, StationMission) and self.plan.exit_time:
            return self.plan.coverage.decide(
                self.plan,
                now,
                self.inputs.deadlines,
                self.inputs.paired_until,
                self.inputs.status,
                optional_pad=self.inputs.optional_pad,
            )
        return self.inputs.missing(now)

    def observe(self, rec: Record, now: int) -> None:
        if self.reason:
            return
        if self.inputs.optional_pad and rec.topic == topics.INPUT:
            # Station arbitrates B and takeover before interpreting manual
            # controls. The archive subscription has no lease or vote.
            return
        if self.plan and rec.topic == MOTION:
            view = self.plan.view
            pending = not self.start and not self.plan.active
            prior = view.stamp
            issue: str = view.update(rec, now, bool(self.ready), pending=pending)
            # The archive trigger is emitted by READY. A fresh pose may
            # admit reservation before then. Actual launch still requires
            # both recording and fresh, continuous rest evidence.
            if not issue and view.stamp == prior:
                return
            if pending and view.waiting and now < view.until:
                if self.plan.start_clear or view.still():
                    view.waiting = False
            if issue:
                self.stop(issue)
                return
        else:
            if (
                rec.topic == topics.CHECKERBOARD
                and rec.publisher
                and rec.publisher == self.inputs.writers.get(rec.topic, rec.publisher)
                and obsolete_exposure(
                    rec.source_ns, self.inputs.stamps.get(rec.topic, 0), rec.received_ns
                )
            ):
                return
            covered = self._at_zero(now)
            if (
                rec.topic in (*topics.METERS, topics.ADC)
                and self.start
                and now >= self.inputs.deadlines.get(rec.topic, 0)
            ):
                covered = not self._coverage(now)
            # R61's first feeder callback was a pre-approval queue tail.
            # Validate its writer and fault flags but give it no freshness
            # or pairing credit. Never skip a gap in an admitted stream.
            if (
                rec.topic in topics.METERS
                and not self.epoch
                and not self.session
                and rec.topic not in self.inputs.stamps
                and rec.publisher
                and rec.source_ns
                and 0 < rec.source_ns <= (rec.dds_received_ns or 0) <= rec.received_ns
                and rec.received_ns - rec.source_ns >= FRESH_NS
                and now - (rec.received_ns - rec.source_ns) < self.deadline - WAIT_NS
            ):
                data = rec.message
                if (
                    self.inputs.writers.setdefault(rec.topic, rec.publisher)
                    == rec.publisher
                    and not data["status"]
                    and not data["overcurrent"]
                    and data["current"] >= 0
                    and all(
                        math.isfinite(data[k]) for k in ("current", "voltage", "power")
                    )
                ):
                    return
            issue = self.inputs.observe(rec, now, covered=covered)
        if issue:
            self.stop(issue)
            return
        status: dict[str, Any] = self.inputs.status
        if (
            rec.topic == topics.INPUT
            and self.plan
            and self.plan.batch
            and not self.start
            and (
                self.inputs.button
                or not (self.inputs.optional_pad or self.inputs.clear)
            )
        ):
            self.stop("manual_takeover")
            return
        if not status:
            return
        if self.epoch and status["epoch"] != self.epoch:
            if (
                self.supervising
                and self.plan
                and self.plan.vote
                and self.plan.final_vote
                and self.plan.agreed
                and status["stop_reason"] == "release"
                and not status["session"]
                and not status["duty_cycle"]
                and not self.inputs.visible
            ):
                self.stop(self.plan.success)
            else:
                self.stop(status["stop_reason"] or "epoch_changed")
            return
        if status["writer_gid"] and not status["accepted"] and self.epoch:
            self.stop(status["reason"] or "rejected")
            return
        if status["session"]:
            if (
                not self.epoch
                or (self.session and self.session != status["session"])
                or (not self.supervising and not self.acquiring)
            ):
                self.stop("unexpected_session")
                return
            self.session = status["session"]
        elif self.session:
            self.stop("session_lost")
            return
        if not self.session:
            return
        if not status["permitted"]:
            self.stop("permission_lost")
            return
        phase: str = status["phase"]
        if self.start:
            if (
                not (self.inputs.optional_pad or self.inputs.clear)
                or self.inputs.button
            ):
                self.stop("manual_takeover")
            elif phase not in ("confirmed", "running") or (
                self.running and phase != "running"
            ):
                self.stop("authorization_lost")
            else:
                if (
                    self.pickup
                    and rec.topic in topics.METERS
                    and now < self.inputs.deadlines[rec.topic]
                ):
                    mission = (
                        self.plan if isinstance(self.plan, StationMission) else None
                    )
                    can_pause = bool(
                        mission and mission.can_pause(now, self.inputs.visible)
                    )
                    self.pickup.observe(
                        rec.topic,
                        self.inputs.stamps[rec.topic],
                        rec.message["current"],
                        rec.received_ns,
                        status,
                        allow_pause=can_pause,
                    )
                    if self.pickup.verified:
                        self.reseat_mm = None
                    if self.pickup.loss:
                        self.stop(self.pickup.loss.reason)
                        return
                    interruption = self.pickup.interruption
                    if can_pause and mission and interruption:
                        assert (
                            interruption.station_a is not None
                            and interruption.far_a is not None
                        )
                        mission.pause(
                            now,
                            interruption.stamp_ns,
                            interruption.station_a,
                            interruption.far_a,
                        )
                        self.renew = 0
                if self.plan:
                    if rec.topic in topics.METERS:
                        issue = self.plan.load_stop(
                            rec.topic,
                            self.inputs.stamps[rec.topic],
                            rec.message["current"],
                        )
                        if issue:
                            self.stop(issue)
                            return
                    self._round_trip(status, now, rec.received_ns)
                elif self.inputs.visible:
                    self.stop(
                        "checkerboard_clear" if self.running else "placement_lost"
                    )
                else:
                    self._limits(status, now)
            return

        if phase == "running" or (
            phase != "positioning"
            and (status["requested_voltage"] or status["duty_cycle"])
        ):
            self.stop("unapproved_motion")
            return
        if (
            self._at_zero(now)
            and self.inputs.missing(now)
            and (self.inputs.optional_pad or self.inputs.clear)
            and not self.inputs.button
        ):
            return
        resting: bool = bool(
            self.inputs.board.evidence(
                now, visible=bool(self.plan and self.plan.start_clear)
            )
            and not self.inputs.missing(now)
            and (self.inputs.optional_pad or self.inputs.clear)
            and status["mode"] == "free"
            and not status["awaiting_neutral"]
            and not any(
                status[k]
                for k in (
                    "requested_voltage",
                    "limited_voltage",
                    "ramped_voltage",
                    "duty_cycle",
                )
            )
            and abs(status["measured_voltage"]) <= ZERO_VOLTS
        )
        if self.plan and self.ready and (not resting or phase == "positioning"):
            self.stop("readiness_lost")
            return
        if not resting or phase == "positioning":
            self.ready = self.confirmed = 0
            self.pressed = self.released = False
            if not resting or self.inputs.button:
                self.since = 0
            elif not self.since:
                self.since = now
            return
        if (
            phase not in ("ready", "pressed", "confirmed")
            or status["owner"] != "reserved"
            or status["owner_id"] != self.driver
            or (
                not self.inputs.optional_pad
                and status["operator_address"] != self.inputs.address
            )
            or not status["placement_stable"]
        ):
            self.stop("reservation_mismatch")
            return
        if not self.ready:
            if phase != "ready" or self.inputs.button or not self.since:
                self.stop("missing_ready_evidence")
                return
            self.ready = self.inputs.stamps[topics.STATUS]
        if self.plan and self.plan.batch:
            if self.inputs.button or phase == "pressed":
                self.stop("manual_takeover")
                return
            self.released = (
                self.inputs.optional_pad
                or self.inputs.stamps[topics.INPUT] > self.ready
            )
        elif (
            rec.topic == topics.INPUT and self.inputs.stamps[topics.INPUT] > self.ready
        ):
            if self.inputs.button:
                if self.released:
                    self.stop("repeated_confirmation")
                self.pressed = True
            elif self.pressed:
                self.released = True
        if (
            phase == "confirmed"
            and self.released
            and now - self.since >= int(SETTLE_SECONDS * 1e9)
        ):
            if not self.confirmed:
                self.confirmed = rec.received_ns
            if self.supervising or (
                status["writer_gid"] == self.supervisor
                and status["operation"] == Operation.PERMIT
                and status["accepted"]
                and status["command_stamp_ns"] > self.confirmed
            ):
                if self.plan:
                    if (
                        self.reseat_mm is not None
                        and abs(self.plan.view.mm - self.reseat_mm) > 3
                    ):
                        self.stop("recovery_pose_changed")
                        return
                    if self.plan.view.waiting or self.plan.view.until <= now:
                        return
                    reason: str = self.plan.launch(now)
                    if reason in ("initial_rest_unverified", "wall_rest_unverified"):
                        self.plan.view.waiting = True
                        return
                    if reason:
                        self.stop(reason)
                        return
                self.start = now
                self.renew = 0

    def _round_trip(self, s: dict[str, Any], now: int, wall: int) -> None:
        assert self.plan is not None
        self.running = s["phase"] == "running"
        if (
            s["owner"] != ("autonomous" if self.running else "reserved")
            or s["owner_id"] != self.driver
            or s["mode"] != "free"
            or (
                not self.inputs.optional_pad
                and s["operator_address"] != self.inputs.address
            )
            or s["awaiting_neutral"]
        ):
            self.stop("ownership_lost")
            return
        if self._waiting_at_rest(now):
            return
        before: float = self.plan.target
        reason: str = self.plan.observe(
            s, self.inputs.visible, self.inputs.stamps[topics.CHECKERBOARD], now, wall
        )
        if (
            not reason
            and not self.reason
            and isinstance(self.plan, Flying)
            and self.plan.drive
        ):
            reason = self.plan.drive.update(self.plan, s, now, wall)
        if reason:
            self.stop(reason)
        if before != self.plan.target:
            self.renew = 0

    def _limits(self, s: dict[str, Any], now: int) -> None:
        self.running = s["phase"] == "running"
        ramp: float = s["ramped_voltage"]
        bound: float = min(TARGET, (now - self.start) * 1e-9 + RAMP_MARGIN)
        if (
            s["owner"] != ("autonomous" if self.running else "reserved")
            or s["owner_id"] != self.driver
            or s["mode"] != "free"
            or (
                not self.inputs.optional_pad
                and s["operator_address"] != self.inputs.address
            )
            or s["awaiting_neutral"]
            or (self.running and s["requested_voltage"] != TARGET)
            or s["requested_voltage"] not in (0, TARGET)
            or s["limited_voltage"] != s["requested_voltage"]
            or not 0 <= ramp <= bound
            or not math.isclose(
                s["duty_cycle"], ramp * MOTOR_DUTY_CYCLE_PER_VOLT, abs_tol=1e-6
            )
            or not -ZERO_VOLTS <= s["measured_voltage"] <= MEASURED_LIMIT
        ):
            self.stop("outside_clear_limits")

    def tick(self, now: int) -> list[Request]:
        s: dict[str, Any] = self.inputs.status
        missing: str = self.inputs.missing(now)
        settling = self._waiting_at_rest(now)
        if settling:
            missing = next(
                (
                    "stale:" + k
                    for k in self.inputs.required
                    if k != topics.CHECKERBOARD
                    and now >= self.inputs.deadlines.get(k, 0)
                ),
                "unpaired_meters" if now >= self.inputs.paired_until else "",
            )
        elif (
            self.start and isinstance(self.plan, StationMission) and self.plan.exit_time
        ):
            # Authority and output keep their own deadlines. The board
            # and rear landmark share the Station camera budget.
            hard = next(
                (
                    "stale:" + k
                    for k in self.inputs.required
                    if k not in (*topics.METERS, topics.ADC, topics.CHECKERBOARD)
                    and now >= self.inputs.deadlines.get(k, 0)
                ),
                "",
            )
            missing = hard or self._coverage(now)
        # Positioning is complete once the plan has launched
        if not self.start and now >= self.deadline:
            self.stop("positioning_timeout")
        if self.acquiring and not self.session and now >= self.acquire_by:
            self.stop("acquire_timeout")
        if self.epoch and missing and self._at_zero(now):
            # Renew the reservation at zero. Dispatch still requires all
            # observations, including a new pair and a verified rest pose.
            missing = ""
        if self.epoch and missing:
            self.stop(missing)
        if self.plan and self.epoch and not settling:
            issue: str = self.plan.expired(now)
            if issue == "camera_timeout" and not self.start and not self.plan.active:
                self.plan.view.waiting = True
                self.plan.view.window.clear()
            elif issue:
                self.stop(issue)
        if not self.plan and self.start and now - self.start >= MOVE_NS:
            self.stop("movement_timeout")
        if self.pickup and self.pickup.loss:
            self.stop(self.pickup.loss.reason)
        if isinstance(self.plan, StationMission) and self.plan.check_load_since:
            if (
                self.plan.target
                and now - self.plan.check_load_since >= 2_100_000_000
                and (not self.pickup or not self.pickup.verified)
            ):
                self.stop("load_unverified")
        if (
            # R11 verified load, reached the target, then reset its pickup
            # samples as requested voltage reached zero. Only test for
            # starting load while the plan is requesting movement. An
            # actual loss above always cancels, including during coast.
            (self.reseat_mm is not None or getattr(self.plan, "breakaway", False))
            and (self.plan is None or self.plan.target != 0)
            and self.start
            and self.pickup
            and not self.pickup.verified
            and now - self.start >= 2_100_000_000
        ):
            self.stop("load_unverified")
        if self.reason:
            if self.stopped or not self.epoch or s.get("epoch") != self.epoch:
                return []
            self.stopped = True
            if self.supervising:
                return [Request(Operation.WITHDRAW, self.epoch)]
            if self.session:
                op: Operation = (
                    Operation.RELEASE
                    if self.reason
                    == (self.plan.success if self.plan else "checkerboard_clear")
                    else Operation.CANCEL
                )
                return [Request(op, self.session)]
            return []
        if (
            self.plan
            and not self.epoch
            and (now >= self.plan.view.until or self.plan.view.waiting)
        ):
            return []
        if missing or now < self.renew:
            return []
        if not self.epoch:
            if s["session"] or s["awaiting_neutral"] or s["mode"] != "free":
                return []
            # The first supervisor permit can admit ACQUIRE. Wait
            # without authority until this role has a full rest track.
            # Both roles still revalidate at confirmation and launch.
            if (
                isinstance(self.plan, FalconArcReturn)
                and (self.plan.arc or self.plan.front_start)
                and not self.plan.rest_ready(now)
            ):
                return []
            self.epoch = s["epoch"]
        interval = RENEW_NS
        if self.running:
            interval = PERMIT_RENEW_NS if self.supervising else DRIVE_RENEW_NS
        self.renew = now + interval
        if self.supervising:
            if s["phase"] == "confirmed" and not self.start:
                return []
            return [Request(Operation.PERMIT, self.epoch)]
        if not self.acquiring:
            if (
                s["permitted"]
                and s["writer_gid"] == self.supervisor
                and s["accepted"]
                and s["operation"] == Operation.PERMIT
            ):
                self.acquiring = True
                self.acquire_by = now + FRESH_NS
                return [Request(Operation.ACQUIRE, self.epoch)]
            return []
        if not self.session:
            return []
        requests: list[Request] = [Request(Operation.HEARTBEAT, self.session)]
        if self.start:
            requests.append(
                Request(
                    Operation.SET_VOLTAGE,
                    self.session,
                    self.plan.target if self.plan else TARGET,
                )
            )
        return requests
