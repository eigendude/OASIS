################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One local experiment at a time on Station's serialized input timer."""

from __future__ import annotations

import hashlib
import json
import sys
import time
from collections.abc import Callable
from functools import partial
from pathlib import Path
from typing import TYPE_CHECKING

from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train import feasibility
from oasis_control.train import home
from oasis_control.train import jog
from oasis_control.train import regulation
from oasis_control.train import returning
from oasis_control.train import stripe
from oasis_control.train.experiment import CLOCK_SHIFT
from oasis_control.train.experiment import DISPATCH
from oasis_control.train.experiment import LEASE
from oasis_control.train.experiment import LEASE_NS
from oasis_control.train.experiment import MAX_SECONDS
from oasis_control.train.experiment import ZERO
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import check_branch
from oasis_control.train.experiment import preview
from oasis_control.train.failures import Cleanup
from oasis_control.train.journal import Journal
from oasis_control.train.operation import NS
from oasis_control.train.operation import NoMotion
from oasis_control.train.operation import Operation
from oasis_control.train.operation import check_files
from oasis_control.train.operation import stationary_departure
from oasis_control.train.timing import counters
from oasis_control.train.vision import live


if TYPE_CHECKING:
    from oasis_control.input.station_input import StationInput
    from oasis_control.lego_models.station_manager import StationManager


class Experiment:
    transition: jog.Interlock | None = None

    def __init__(
        self, root: Path, station: StationInput, manager: StationManager
    ) -> None:
        self.root: Path = root
        self.station: StationInput = station
        self.manager: StationManager = manager
        self.active: Sequence | None = None
        self.evidence: Evidence
        # Invalidate outstanding previews after a stop, another session
        # or a control service restart during recorder discovery
        self.generation: int = time.monotonic_ns()
        self.interlock: int = getattr(station, "interlock_generation", 0)
        self.session: int = 0
        self.until: float = 0
        self.stopped: int = 0
        self.stopped_mono_ns: int = 0
        self.reader: float = 0
        self.missed: int = 0
        self.result: Row = {}
        self.trace: Journal | None = None
        self.ordinary: bool = False
        self.resident: bool = False
        self.attendance: float = 0
        self.inputs: list[Row] = []
        self.depart: Row = {}
        self.departure_rows: list[Row] = []
        self.handoff: bool = False
        self.seq: int = 0
        self.overflow: bool = False
        self.offset: float = 0
        self.checks: list[tuple[int, tuple[float, float, float, bool]]] = []
        self.latest: dict[str, Row] = {}
        self.pairs: dict[int, dict[str, Row]] = {}
        self.withdrawn: int = 0
        self.timing: Row = {}
        self.interval: Row = {}

    def prepare_preview(self, key: str, digest: str) -> Row:
        """Only immutable plan work. Never prepare a decision or a run."""
        request: Row = cruise.itinerary(self.root, key)
        actual: str = cruise.digest(request)
        if digest != actual:
            raise ValueError("Cruise digest mismatch")
        plan: Row = preview(
            request, json.loads((self.root / "equipment.json").read_bytes())
        )
        plan["digest"] = actual
        return plan

    def observe_sources(self, rows: list[Row]) -> None:
        """Join each delivered measurement once, including idle camera wakes."""
        for row in rows:
            key: str = row["kind"]
            if key == "uno":
                self.latest[key] = row
            elif key in ("raw", "filtered"):
                ns: int = row["ns"]
                self.pairs.setdefault(ns, {})[key] = row
                if len(self.pairs[ns]) == 2:
                    self.latest.update(self.pairs[ns])
                if len(self.pairs) > 8:
                    del self.pairs[min(self.pairs)]

    def verify_zero(self, e: Evidence) -> None:
        now: int = time.time_ns()
        for index, reading in self.checks:
            check_branch(index, reading, e.stops)
        e.check(list(self.latest.values()), now)
        e.fresh(now)
        if not e.zero_ns:
            raise ValueError("Missing measured zero")

    def describe(
        self, msg: Row, state: Row, intake: Callable[[], None] | None = None
    ) -> Row:
        digest: str = msg["digest"]
        if len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
            raise ValueError("Invalid plan digest")
        prepared: Row | None = state.pop("_prepared_preview", None)
        if prepared is not None:
            request: Row = prepared["request"]
            if (
                msg["action"] != "preview"
                or msg["drive"] != request["operation"]
                or digest != prepared["digest"]
                or digest != cruise.digest(request)
            ):
                raise ValueError("Mismatched passive preview")
            check_files(self.root, request)
            if cruise.digest(cruise.limits(self.root)) != request["drive"]["limits"]:
                raise ValueError("Changed preview limits")
        elif "drive" in msg:
            request = cruise.itinerary(self.root, msg["drive"])
            if cruise.digest(request) != digest:
                raise ValueError("Cruise digest mismatch")
            if msg["action"] == "run":
                if not msg.get("resident") or msg.get("recording") != "operational":
                    raise ValueError("Cruise requires resident supervision")
                cruise.guard(self.root, msg["resident"])
        else:
            path: Path = self.root / "plans" / (digest + ".json")
            data: bytes = cruise.readonly(path)
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError("Changed plan")
            request = json.loads(data)
            if "drive" in request:
                raise ValueError("Use resident drive admission")
        plan: Row = (
            prepared
            if prepared is not None
            else preview(
                request,
                json.loads((self.root / "equipment.json").read_text()),
            )
        )
        plan["digest"] = digest
        issues: list[str] = plan["issues"]
        if (
            self.trace
            or state["manual_owner"]
            or state["duty"]
            or not state["supervisor"]
            or state["estop"]
            or not state["endpoint"]
            or state["fault"]
            or state["programmed"] != 0
        ):
            issues.append(
                "Need idle supervised neutral, clear B and sole healthy writer"
            )
        try:
            speed: float = request.get("drive", {}).get("speed_m_s", 0.0)
            entry: Row = request.get("drive", {}).get("entry", {})
            local_view: Row = state.get("view", {})
            if cruise.fixed(request.get("operation", "")):
                local_view = cruise.fixed_view(request, local_view, time.time_ns())
            # A persistent conflict is known before acquisition. Local
            # rest can still authorize a visible fixed-voltage departure.
            if cruise.fixed(request.get("operation", "")) and state.get(
                "fused", {}
            ).get("conflict"):
                rear: float | None = local_view.get("rear_m")
                if rear is None or rear * 1000 < request["policy"]["origin_mm"][0]:
                    regulation.supported(state["fused"], time.time_ns())
            if entry:
                departure.origin(state, time.time_ns(), entry["origin_mm"])
            if speed:
                if request["drive"].get("global_departure"):
                    departure.origin(state, time.time_ns())
                if speed * 1000 not in regulation.COMMISSIONED and not (
                    request["drive"].get("trial") is True
                    and speed * 1000 in regulation.PILOTS
                ):
                    issues.append(
                        "Speed not commissioned or selected for a supervised trial"
                    )
                if not regulation.supported(state.get("fused", {}), time.time_ns()):
                    issues.append("No fresh matched fused velocity")
            self.station.require_neutral()
            e: Evidence = Evidence(plan["request"]["stops"])
            local: bool = "pulse_ms" in request.get("drive", {})
            mission: bool = request.get("drive", {}).get("station") is True
            if mission:
                returning.select(state, time.time_ns(), request["operation"])
            if state.get("firmware_direction") == "reverse":
                if not (mission or local or cruise.fixed(request.get("operation", ""))):
                    raise ValueError("Require resident direction transition")
                e.direction = -1
                if not local and local_view.get("rear_m") is None:
                    departure.origin(state, time.time_ns(), attended=True)
            if local:
                if intake:
                    # Plan and file checks may span a frame. Take any newer
                    # observation before the single passive screen.
                    intake()
                    state["screen_ns"] = time.time_ns()
                feasibility.require(
                    feasibility.evaluate(
                        state,
                        request["drive"],
                        state.get("screen_ns") or time.time_ns(),
                    )
                )
            self.verify_zero(e)
        except (ValueError, RuntimeError) as error:
            issues.append(str(error))
        return plan

    def begin(self, msg: Row, state: Row) -> None:
        now: float = time.monotonic()
        sid: int = msg["session"]
        if (
            self.trace
            or type(sid) is not int
            or not 0 < sid < 10**19
            or not 0 <= now - msg["sent"] < DISPATCH
            or ("drive" in msg and now >= msg.get("launch_deadline", now + DISPATCH))
        ):
            raise ValueError("Busy or stale request")
        path: Path = self.root / str(sid)
        if not path.is_dir() or path.is_symlink():
            raise ValueError("Missing private session")
        plan: Row = {}
        if msg["action"] == "run":
            if (
                msg.get("generation") != self.generation
                or msg.get("supervisor") != state["supervisor"]
            ):
                raise ValueError("Preview cancelled or supervisor changed")
            plan = self.describe(msg, state)
            if (
                plan["issues"]
                or msg["clear"] != plan["topology"]
                or plan != msg["plan"]
            ):
                raise ValueError(f"Plan or clearance rejected {plan['issues']}")
        elif msg["action"] != "observe" or not 1 <= msg["seconds"] <= MAX_SECONDS:
            raise ValueError("Invalid observation")
        if plan and ("route" in plan["request"]) != (msg.get("mode") == "event"):
            raise ValueError("Wrong execution mode")
        self.ordinary = msg.get("recording") == "operational"
        self.resident = "resident" in msg
        if self.resident and not self.ordinary:
            raise ValueError("Resident mode requires ordinary recording")
        self.transition = None
        self.inputs.clear()
        self.depart = {}
        self.departure_rows.clear()
        self.attendance = 0
        self.reader = 0
        if self.ordinary:
            if (
                not plan
                or not plan["request"].get("operation")
                or "reader" in msg
                or msg.get("pre_roll_s") != 0
            ):
                raise ValueError("Operational journal requires a reviewed operation")
            pending: Row = json.loads((self.root / "operation.pending").read_bytes())
            if (
                pending["session"] != sid
                or pending["digest"] != plan["digest"]
                or pending["reserved_s"] != plan["seconds"] + 1
                or pending["recording"] != "operational"
            ):
                raise ValueError("Reservation mismatch")
            if self.resident:
                if (
                    not msg["resident"]
                    or pending.get("resident") != msg["resident"]
                    or pending.get("supervision") != "dualsense"
                ):
                    raise ValueError("Resident reservation mismatch")
            else:
                if "resident" in pending:
                    raise ValueError("Wrong supervision mode")
                self.supervision(msg, state, time.monotonic())
        else:
            self.reader = msg["reader"]
            if not 0 <= now - self.reader < LEASE:
                raise ValueError("Missing recorder")
        if (path / "owner.jsonl").exists():
            raise ValueError("Session already used")
        self.generation += 1
        self.session = sid
        self.result = {"phase": "observe", "session": sid}
        self.seq = self.stopped = self.stopped_mono_ns = self.withdrawn = 0
        self.overflow = False
        self.offset = time.time() - now
        self.until = now + msg.get("seconds", 0)
        optional: bool = self.resident and self.ordinary and "drive" in msg
        journal: Path = path / "owner.jsonl"
        self.trace = Journal(journal if optional else journal.open("x"), drive=optional)
        if optional:
            self.result.update(
                resident=msg["resident"],
                operation=msg["drive"],
                digest=msg["digest"],
                owner_accepted=False,
                positive_pwm=False,
                diagnostic_loss=0,
            )
        self.offer(
            {
                "request": msg,
                "plan": plan,
                "wall_ns": time.time_ns(),
                "clock": now,
                "state": state,
            }
        )
        if plan:
            if plan["request"].get("operation"):
                check_files(self.root, plan["request"])
            self.evidence = Evidence(plan["request"]["stops"])
            drive: Row = plan["request"].get("drive", {})
            if (
                drive.get("station")
                or "pulse_ms" in drive
                or state.get("firmware_direction") == "reverse"
            ):
                if not self.resident:
                    raise ValueError("Direction requires resident admission")
                self.evidence.direction = (
                    -1 if state.get("firmware_direction") == "reverse" else 1
                )
                self.transition = jog.Interlock(
                    drive, plan["request"]["policy"], time.time_ns()
                )
                self.result.update(
                    transition="zero", direction=self.transition.direction
                )
            self.missed = state["missed_batches"]
            if not 0 <= time.monotonic() - msg["sent"] < DISPATCH:
                raise ValueError("Expired while opening journal")
            if self.resident:
                self.station.bind_stop(sid)
                self.supervision(msg, state, time.monotonic())
                entry: float = time.monotonic()
                if not entry < min(
                    msg["sent"] + DISPATCH, msg.get("launch_deadline", entry + DISPATCH)
                ):
                    raise ValueError("Expired during stop channel check")
            self.station.acquire()
            self.active = Sequence(plan, now)
            self.active.renew(msg["sent"], time.monotonic())
            self.result.update(phase="run", pwm=0, index=0, confirmed_ns=0)
            if self.resident:
                self.result.update(
                    resident=msg["resident"],
                    supervision="dualsense",
                    route_deadline=now + plan["seconds"],
                    laps=[],
                    leg="origin",
                )
            if "drive" in plan["request"]:
                self.result.update(
                    drive=plan["request"]["drive"],
                    owner_accepted=True,
                    drive_start=now,
                    lap_count=0,
                    speed_m_s=None,
                )
            if plan["request"].get("operation"):
                self.result.update(
                    operation=plan["request"]["operation"], return_requested=False
                )

    def supervision(self, msg: Row, state: Row, now: float) -> None:
        # Console receipt is sampled only on a real SSH pulse. An owner
        # tick or a client renewal alone cannot extend this deadline
        if self.resident:
            channel = self.station.channel
            if (
                not channel
                or channel.session != msg.get("session", self.session)
                or "attendance" in msg
                or not channel.receipt <= now < channel.deadline
            ):
                raise ValueError("DualSense supervision expired")
            # The deadline includes source age already spent in transport
            self.attendance = channel.receipt
        elif msg:
            pulse: float = msg["attendance"]
            if type(pulse) is not float or not self.attendance <= pulse <= msg["sent"]:
                raise ValueError("Invalid attendance receipt")
            self.attendance = pulse
        if not 0 <= now - self.attendance < 0.2:
            raise ValueError("Attendance expired")
        if state.get("electrical_ready") is not True:
            raise ValueError("Missing or ambiguous direct source")

    def check_departure(self, msg: Row, state: Row) -> None:
        """Corroborate the typed client failure against the owner's own batches."""
        assert self.active
        plan: Row = self.active.plan["request"]
        start: int = self.depart.get("decision_ns", 0)
        now: int = time.time_ns()
        if (
            plan["legs"][1]["kind"] != "depart"
            or "origin_mm" not in self.depart
            or state["estop"]
            or state["manual_owner"]
            or state["ff"] != [0, 0]
            or not self.evidence.confirmed
            or state["programmed"] != self.evidence.target
            or not 0 < start <= self.evidence.changed < now
            or now - start >= plan["legs"][1]["budget_s"] * NS
            or not self.evidence.confirmed <= msg["decision_ns"] <= now
            or now - msg["decision_ns"] >= LEASE_NS
            or not self.still_at_origin(now)
        ):
            raise ValueError("Unverified departure failure")
        # Include raw pairs received since the client's last decision
        screen: Operation = Operation(plan)
        for row in self.departure_rows:
            if row["kind"] == "raw" and row["ns"] > start:
                screen.electrical(row["ns"], row["values"])

    def still_at_origin(self, now: int) -> bool:
        stream: stripe.Stream = stripe.Stream(self.depart["policy"])
        rows: list[Row] = [
            stream.read(r, now)
            for r in self.departure_rows
            if r["kind"] == "station" and r["ns"] >= self.depart["decision_ns"]
        ]
        return stationary_departure(
            rows,
            self.depart["policy"],
            self.depart["origin_mm"],
            self.depart["decision_ns"],
            now,
        )

    def check_handoff(
        self, msg: Row, state: Row, rows: list[Row], volts: list[float], now: float
    ) -> None:
        self.station.check_handoff()
        pulse: bool = (
            msg.get("action") == "status" and msg.get("session") == self.session
        )
        self.supervision(msg if pulse else {}, state, now)
        self.departure_rows.extend(r for r in rows if r["kind"] == "station")
        if (
            state["estop"]
            or state["manual_owner"]
            or state["autonomous"]
            or state["duty"]
            or not state["endpoint"]
            or state["ff"] != [0, 0]
            or not live(state, time.time_ns())
            or not self.still_at_origin(time.time_ns())
            or abs(time.time() - now - self.offset) > CLOCK_SHIFT
            or any(not -ZERO <= v <= self.evidence.stops["rail_v"] for v in volts)
            or any(
                len(row.get("tap_v", ())) != 2 for row in rows if row["kind"] == "uno"
            )
        ):
            raise ValueError("Unsafe departure withdrawal")

    def fail_handoff(self, reason: str) -> None:
        self.handoff = False
        self.result.update(protected=True, withdrawal_error=reason)
        if not self.station.estop:
            self.station.protect()

    def end(self, reason: str, protect: bool = False) -> None:
        if self.handoff and protect:
            self.fail_handoff(reason)
        if not self.trace or self.stopped:
            return
        powered: bool = self.active is not None or self.station.leased
        self.active = None
        self.timing["withdraw_start"] = counters()
        self.stopped_mono_ns = self.timing["withdraw_start"][0]
        original: BaseException | None = sys.exception()
        try:
            if protect and powered:
                self.station.protect()
                self.timing["stop"] = getattr(self.station, "stop_timing", {})
            else:
                self.station.release()
        except BaseException as exc:
            self.result.setdefault("failure", reason)
            self.result["withdrawal_error"] = repr(exc)
            if self.handoff:
                cleanup: Cleanup = Cleanup()
                with cleanup.attempt("protect failed withdrawal"):
                    self.fail_handoff(repr(exc))
                cleanup.finish()
            if original is None or original is exc:
                raise
            original.add_note(f"Withdrawal: {exc!r}")
            for note in getattr(exc, "__notes__", []):
                original.add_note(note)
            raise original from exc
        self.timing["withdraw_end"] = counters()
        self.stopped = self.timing.get("stop", {}).get(
            "withdraw_wall_ns", time.time_ns()
        )
        self.until = time.monotonic() + 1
        self.result.update(
            phase="withdrawal",
            reason=reason,
            pwm=0,
            stop_ns=self.stopped,
            protected=(powered and (protect or self.station.estop))
            or self.result.get("protected", False),
        )

    def correction(self, msg: Row, state: Row) -> None:
        """A correction never reopens a withdrawn lease or a failed visit."""
        assert self.active
        route: Row = self.active.plan["request"]
        drive: Row = route["drive"]
        direction: str = msg["correction"]
        now: int = time.time_ns()
        spec: home.Envelope = home.profile(direction, home.REVIEWED)
        initial: home.Envelope = home.profile(drive["direction"], home.REVIEWED)
        selected: Row = returning.select(
            state, now, f"drive-station-{direction}-dock", correction=True
        )
        if (
            not drive.get("station")
            or self.transition
            or self.result.get("corrected")
            or not self.result.get("motion")
            or not self.evidence.zero_ns
            or msg["index"] != self.active.index
            or self.active.index != len(route["route"]) - 3
            or self.active.count()
            or spec.dock_pwm != route["route"][-2]
            or selected["distance_m"] > initial.correction_m
        ):
            raise ValueError("Unverified correction")
        self.transition = jog.Interlock(
            dict(drive, direction=direction), route["policy"], now
        )
        self.result.pop("motion", None)
        self.result.update(corrected=True, transition="zero", direction=direction)

    def direction_check(
        self, rows: list[Row], state: Row, renewal: bool, deadline: float
    ) -> bool:
        guard: jog.Interlock | None = self.transition
        if not guard:
            return False
        now: int = time.time_ns()
        e: Evidence = self.evidence
        # Check the sample age *after* consuming this batch. observe still
        # rejects gaps between exposures, faults and reordered samples.
        guard.begin_view(state, now)
        if guard.issued:
            guard.powered = e.confirmed
            guard.polarity = e.polarity_ns
        guard.observe(rows, now)
        if self.result.get("return_requested"):
            raise ValueError("Interrupted direction transition")
        if not renewal:
            guard.check_view(state, now)
            return False
        if guard.prepare(e, state, now):
            self.station.select_direction(guard.sign < 0, deadline)
            guard.selected = time.time_ns()
            e.select(guard.sign, guard.selected)
            self.result.update(selected_ns=guard.selected, origin_mm=guard.origin)
            if guard.distributed:
                self.result["selection_origin"] = guard.proof
            return True
        return False

    def local_tail(self, rows: list[Row], state: Row, now: float) -> None:
        guard: jog.Interlock | None = self.transition
        if guard and guard.pulse:
            if guard.off and not self.evidence.zero_ns:
                raise ValueError("Lost zero during rest check")
            if self.evidence.zero_ns and not guard.off:
                guard.off = self.evidence.zero_ns
                guard.points.clear()
            wall: int = time.time_ns()
            guard.observe(rows, wall)
            guard.check_view(state, wall)
            self.result.update(
                transition="rest check", motion=guard.motion, off_ns=guard.off
            )
            if now >= self.until:
                self.result.update(
                    rest_mm=guard.finish(wall),
                    rest_ns=guard.last,
                    transition="rest verified",
                )

    def offer(self, receipt: Row) -> None:
        """A failed optional writer loses diagnostics, never the control state."""
        assert self.trace
        try:
            self.trace.offer(receipt)
        except (BufferError, RuntimeError, OSError) as error:
            if (
                self.result.get("drive", {}).get("station")
                or (self.transition and self.transition.pulse)
            ) or (
                not self.result.get("drive") and "diagnostic_loss" not in self.result
            ):
                raise
            self.result.setdefault("diagnostic_error", repr(error))
            self.result["diagnostic_loss"] = self.result.get("diagnostic_loss", 0) + 1

    def close(self) -> None:
        cleanup: Cleanup = Cleanup()
        with cleanup.attempt("owner shutdown"):
            self.end("process shutdown", True)
        if self.trace:
            trace: Journal = self.trace
            self.trace = None
            if "diagnostic_loss" in self.result:
                try:
                    trace.close()
                except (BufferError, RuntimeError, OSError) as error:
                    self.result.setdefault("diagnostic_error", repr(error))
                if (
                    self.result.get("drive", {}).get("station")
                    or (self.transition and self.transition.pulse)
                ) and (
                    self.result.get("diagnostic_error") or trace.written != self.seq + 1
                ):
                    self.result.update(
                        journal_error="Incomplete resident motion journal"
                    )
                # Include all unconfirmed writes, including the header
                self.result["diagnostic_loss"] = self.seq + 1 - trace.written
                cleanup.finish()
                return
            with cleanup.attempt("owner journal"):
                trace.close()
            if cleanup.errors:
                self.result.update(journal_error=repr(cleanup.errors[-1][1]))
            elif (
                self.result.get("drive")
                and self.result.get("protected")
                and not self.overflow
                and trace.written == self.seq + 1
            ):
                # The writer drained the header and every numbered batch
                self.result.update(
                    journal_rows=self.seq, journal_bytes=trace.bytes_written
                )
        cleanup.finish()

    def tick(
        self,
        msg: Row,
        state: Row,
        batch: Row,
        views: list[Row],
        start: float,
        collect: Callable[[Row, Row], None] | None = None,
    ) -> Row:
        self.timing = {**self.interval, "after_poll": counters()} if self.trace else {}
        self.interval = {}
        m: StationManager = self.manager
        if collect and self.transition and msg.get("action") != "stop":
            # A detector packet can land between the service poll and this
            # tick. One nonblocking intake, before *all* evidence checks.
            self.timing["pre_intake_age_s"] = state.get("camera_age")
            collect(state, batch)
            self.timing["intake_ns"] = time.time_ns()
        rows: list[Row] = batch["rows"]
        receipt: Row = {
            "clock": start,
            "wall_ns": time.time_ns(),
            "measurements": batch,
            "meters": list(m.meters),
            "views": views,
            "checks": list(m.branch_checks),
            "reader": self.reader,
            "attendance": msg.get("attendance"),
            "client_reader": msg.get("reader"),
            "raw_volts": list(m.raw_volts),
            "client_sent": msg.get("sent"),
            "clock_after_read": time.monotonic(),
            "journal_peak": self.trace.peak if self.trace else None,
            "state": state,
        }
        full: bool = any(
            len(q) == q.maxlen
            for q in (m.scans, m.meters, m.pairs, m.branch_checks, m.raw_volts)
        )
        volts: list[float] = list(m.raw_volts)
        m.scans.clear()
        m.meters.clear()
        m.pairs.clear()
        m.branch_checks.clear()
        m.raw_volts.clear()
        self.checks = receipt["checks"]
        self.observe_sources(rows)
        interlock: int = getattr(self.station, "interlock_generation", 0)
        if self.interlock != interlock:
            self.interlock = interlock
            self.generation += 1
        reply: Row = {"generation": self.generation}
        action: str = msg.get("action", "")
        if action == "stop":
            self.generation += 1
            if msg.get("failed"):
                if msg.get("session", self.session) == self.session:
                    self.end("capture client failure", True)
            else:
                self.end("operator cancellation")
        elif action == "preview":
            take: Callable[[], None] | None = None
            if (
                collect
                and not self.trace
                and not state.get("duty")
                and state.get("programmed") == 0
            ):
                take = partial(collect, state, batch)
            reply["plan"] = self.describe(msg, state, take)
        elif action in ("run", "observe"):
            self.begin(msg, state)
            # Inspect the acquisition queue too. A meter pair can straddle
            # the boundary, so include any already received opposite half.
            if self.active:
                stamps: set[int] = {
                    r["ns"] for r in rows if r["kind"] in ("raw", "filtered")
                }
                prefix: list[Row] = [
                    other
                    for stamp, halves in self.pairs.items()
                    if stamp in stamps
                    for other in halves.values()
                    if other not in rows
                ]
                rows = prefix + rows
                receipt["prior_halves"] = prefix
        elif action not in ("", "status", "renew"):
            raise ValueError("Unknown action")
        if not self.trace:
            return reply
        now: float = time.monotonic()
        if self.resident and self.station.input_events:
            receipt["controller_events"] = self.station.input_events
            self.station.input_events = []
        if self.active and not self.station.leased:
            if action == "renew" and msg.get("session") == self.session:
                receipt["event"] = msg
            if self.resident and self.station.channel_fault:
                self.end("DualSense stop channel lost", True)
            elif self.resident and not self.station.estop:
                if any(
                    e["cause"] == "manual_takeover" and e["session"] == self.session
                    for e in receipt.get("controller_events", ())
                ):
                    self.end("manual takeover")
                else:
                    self.end("Unexpected resident lease loss", True)
            else:
                self.end(
                    "B emergency stop"
                    if self.station.estop
                    else "controller cancellation"
                )
        if self.active:
            try:
                renewal: bool = action == "renew" and msg.get("session") == self.session
                events: bool = "route" in self.active.plan["request"]
                no_motion: bool = False
                if events:
                    if renewal:
                        receipt["event"] = msg
                        if "withdraw" in msg or "failure_kind" in msg:
                            if (
                                not self.ordinary
                                or self.active.index != 1
                                or msg.get("index") != 1
                                or msg.get("failure_kind") != NoMotion.code
                                or not msg.get("withdraw")
                            ):
                                raise ValueError(
                                    str(msg.get("withdraw") or "Invalid withdrawal")
                                )
                            no_motion = True
                if renewal:
                    if "refresh_ns" in msg:
                        raise ValueError("Obsolete circulation request")
                    self.active.renew(
                        msg["sent"],
                        now,
                        event=(
                            msg if self.resident and self.ordinary and events else None
                        ),
                    )
                    if not self.ordinary:
                        self.reader = msg["reader"]
                if full or batch["overflow"]:
                    raise ValueError("Feedback queue full")
                if state["fault"] or state["missed_batches"] != self.missed:
                    raise ValueError(state["fault"] or "Unmatched ADC or timer")
                if not state["endpoint"] or not self.station.leased:
                    raise ValueError("Lost exclusive Station authority")
                if abs(time.time() - now - self.offset) > CLOCK_SHIFT:
                    raise ValueError("Clock discontinuity")
                if (
                    not self.result.get("drive")
                    or self.result["drive"].get("station")
                    or (self.transition and self.transition.pulse)
                ):
                    self.trace.check()
                if self.ordinary:
                    self.supervision(msg if renewal else {}, state, now)
                    if self.resident and renewal:
                        self.result["leg"] = msg["leg"]
                        if self.result.get("drive", {}).get("station"):
                            self.result["mission"] = msg["mission"]
                            # Keep the last visit even when this renewal also
                            # ends the lease before the ordinary status copy.
                            if "motion" in msg and not self.transition:
                                self.result["motion"] = msg["motion"]
                        if "departure_s" in self.result.get("drive", {}):
                            self.result["waiting"] = msg.get("waiting", "")
                            if "global_origin" in msg:
                                self.result["departure_cameras"] = [
                                    v["camera"] for v in msg["global_origin"]["cameras"]
                                ]
                            elif "origin_mm" in msg:
                                self.result["departure_cameras"] = [1]
                        if "travel" in msg:
                            self.result["travel"] = msg["travel"]
                        if "gate" in msg:
                            self.result["gate"] = msg["gate"]
                        if "regulation" in msg:
                            self.result["regulation"] = msg["regulation"]
                        elif msg["leg"] != "cruise":
                            self.result.pop("regulation", None)
                        if "lap" in msg:
                            if self.result.get("drive"):
                                cruise.record_lap(self.result, msg["lap"])
                            else:
                                self.result["laps"] = [*self.result["laps"], msg["lap"]]
                elif state.get("recording_ready") is False:
                    raise ValueError("Recording relay unavailable")
                elif not 0 <= now - self.reader < LEASE:
                    raise ValueError(f"Recorder age {now - self.reader} s")
                if now - start >= DISPATCH:
                    raise ValueError(f"Decision age {now - start} s")
                for index, reading in self.checks:
                    check_branch(index, reading, self.evidence.stops)
                if any(
                    not -ZERO
                    <= self.evidence.direction * v
                    <= self.evidence.stops["rail_v"]
                    for v in volts
                ):
                    raise ValueError("Unpaired rail limit")
                self.evidence.check(rows, time.time_ns())
                # A continuous route may keep index 1 after departure
                if self.depart and renewal and "motion" in msg:
                    self.depart = {}
                    self.departure_rows.clear()
                if self.depart:
                    self.departure_rows.extend(
                        r for r in rows if r["kind"] in ("station", "raw")
                    )
                    if len(self.departure_rows) > 256:
                        raise ValueError("Departure input queue full")
                if action == "run":
                    # Earlier samples can veto, but cannot authorize drive
                    self.evidence.request(0, time.time_ns())
                if not self.evidence.last.get("pair") or not self.evidence.last.get(
                    "uno"
                ):
                    if no_motion or now - self.active.start >= LEASE:
                        raise ValueError("Missing initial feedback")
                else:
                    self.evidence.fresh(time.time_ns())
                    prior: int = self.active.index
                    mission: bool = self.result.get("drive", {}).get("station") is True
                    if mission and renewal:
                        if "correction" in msg:
                            self.correction(msg, state)
                        if (
                            self.active.index == len(self.active.plan["commands"]) - 3
                            and msg["index"] == self.active.index + 1
                            and not self.transition
                        ):
                            raise ValueError("Correction requires a new interlock")
                    guard: jog.Interlock | None = self.transition
                    selecting: bool = self.direction_check(
                        rows,
                        state,
                        renewal,
                        min(
                            start + DISPATCH,
                            self.active.issued + DISPATCH,
                            self.attendance + 0.2,
                        ),
                    )
                    if guard:
                        self.result.update(
                            transition=guard.stage, verified_ns=guard.verified
                        )
                        if guard.issued:
                            self.result.update(
                                polarity_ns=guard.polarity, powered_ns=guard.powered
                            )
                    due: bool = bool(guard and guard.due())
                    if self.result.get("drive") and cruise.expiring(self.result, now):
                        self.station.check_lease(now + DISPATCH)
                        self.end("cruise expired")
                        self.evidence.request(0, self.stopped)
                        command = None
                    elif due:
                        command = None
                    elif events:
                        command = self.active.event(
                            now, self.evidence, msg if renewal else {}
                        )
                    else:
                        command = self.active.proposal(now, self.evidence)
                    drive: Row = self.result.get("drive", {})
                    if drive and command is not None and self.active:
                        count: int = self.active.count()
                        cruising: bool = (
                            self.active.index == 2
                            if drive.get("speed_m_s")
                            else count == drive["pwm"]
                        )
                        if (
                            cruising
                            and prior != self.active.index
                            and drive["continuous_s"] is not None
                        ):
                            self.result["cruise_deadline"] = now + drive["continuous_s"]
                        if not cruising:
                            self.result.pop("cruise_deadline", None)
                    if command is None:
                        if guard and (
                            not due or not guard.powered or not guard.polarity
                        ):
                            raise ValueError(
                                "Missing pulse or signed electrical confirmation"
                            )
                        if not self.stopped:
                            self.end("completed")
                            self.evidence.request(0, self.stopped)
                    else:
                        value, deadline = command
                        if "cruise_deadline" in self.result:
                            deadline = min(deadline, self.result["cruise_deadline"])
                        assert self.active is not None
                        p: int = self.active.count()
                        if (
                            p
                            and prior != self.active.index
                            and not self.evidence.target
                            and self.evidence.zero_ns <= self.evidence.changed
                        ):
                            raise ValueError("Need post-acquisition zero")
                        deadline = min(
                            deadline,
                            start + DISPATCH,
                            (
                                self.attendance + 0.2
                                if self.ordinary
                                else self.reader + LEASE
                            ),
                            now
                            + LEASE
                            - (
                                time.time_ns()
                                - min(self.evidence.last[k] for k in ("uno", "pair"))
                            )
                            / 1e9,
                        )
                        if self.resident:
                            if not self.station.channel:
                                raise ValueError("Lost DualSense channel")
                            deadline = min(deadline, self.station.channel.deadline)
                        if guard and guard.issued:
                            # A pulse has one positive publication. Even an
                            # unchanged renewal may only check authority
                            value = None
                        if selecting:
                            value = None
                        if no_motion:
                            self.check_departure(msg, state)
                            self.station.check_lease(deadline)
                            self.station.hold_for_zero()
                            self.handoff = True
                            self.result.update(failure_kind=NoMotion.code)
                            self.end(NoMotion.reason)
                            self.evidence.request(0, self.stopped)
                        elif value is None:
                            self.station.check_lease(deadline)
                            receipt.update(check_only=True, deadline=deadline)
                        else:
                            if guard and p:
                                if (guard.pulse or mission) and (
                                    msg.get("selected_ns") != guard.selected
                                    or msg.get("direction") != guard.direction
                                    or msg.get("requested") != p
                                    or not guard.verified
                                    < msg["decision_ns"]
                                    <= time.time_ns()
                                ):
                                    raise ValueError("Stale or mismatched pulse")
                                if mission:
                                    correcting: bool = bool(
                                        self.result.get("corrected")
                                    )
                                    returning.select(
                                        state,
                                        time.time_ns(),
                                        (
                                            f"drive-station-{guard.direction}-dock"
                                            if correcting
                                            else self.result["operation"]
                                        ),
                                        correction=correcting,
                                    )
                                guard.admit(self.evidence, state, time.time_ns())
                                self.result.update(
                                    transition=(
                                        "pulse" if guard.pulse else guard.direction
                                    ),
                                    issued_ns=guard.issued,
                                )
                                if guard.pulse:
                                    self.result["feasibility"] = guard.screen
                                else:
                                    self.transition = None
                            receipt.update(issue_ns=time.time_ns(), deadline=deadline)
                            self.active.previous = self.station.dispatch(
                                value, deadline
                            )
                            if guard and guard.pulse and p:
                                guard.dispatched(deadline)
                            sent: int = time.time_ns()
                            if prior != self.active.index or p != self.evidence.target:
                                self.evidence.request(p, sent)
                                # Only a measured local start is eligible for
                                # the stationary handoff. Never buffer a circuit
                                # of samples or grant that exception while seeking
                                if (
                                    self.ordinary
                                    and not self.transition
                                    and not mission
                                    and self.active.index == 1
                                    and not (
                                        drive
                                        and (
                                            msg.get("acquiring")
                                            or "global_origin" in msg
                                        )
                                    )
                                ):
                                    self.depart = {
                                        **msg,
                                        "policy": self.active.plan["request"]["policy"],
                                    }
                                    self.departure_rows.extend(self.inputs)
                                    self.departure_rows.extend(
                                        r
                                        for r in rows
                                        if r["kind"] in ("station", "raw")
                                    )
                            self.result.update(
                                pwm=p,
                                index=self.active.index,
                                sent_ns=sent,
                                confirmed_ns=self.evidence.confirmed,
                            )
            except (RuntimeError, ValueError, TimeoutError) as error:
                self.end(str(error), True)
        elif self.stopped and (self.handoff or self.result["reason"] == "completed"):
            # Continue checking feedback during the final zero recording
            try:
                if self.handoff:
                    self.check_handoff(msg, state, rows, volts, now)
                if (
                    full
                    or batch["overflow"]
                    or state["fault"]
                    or state["missed_batches"] != self.missed
                ):
                    raise ValueError("Lost feedback during withdrawal")
                for index, reading in self.checks:
                    check_branch(index, reading, self.evidence.stops)
                if any(
                    not -ZERO
                    <= self.evidence.direction * v
                    <= self.evidence.stops["rail_v"]
                    for v in volts
                ):
                    raise ValueError("Unpaired rail limit during withdrawal")
                self.evidence.check(rows, time.time_ns())
                self.evidence.fresh(time.time_ns())
                self.local_tail(rows, state, now)
            except (ValueError, RuntimeError) as error:
                if self.handoff:
                    self.fail_handoff(str(error))
                else:
                    self.result.update(reason=str(error), protected=True)
                    self.station.protect()
        elif not self.stopped and now >= self.until:
            self.end("observed")
        if "diagnostic_loss" in self.result:
            for sample in rows:
                if (
                    sample["kind"] == "uno"
                    and sample.get("firmware_reported")
                    and sample["pwm"] != 0
                ):
                    self.result["positive_pwm"] = True
                    self.result["observed_pwm"] = sample["pwm"]
            if self.active and renewal and not self.transition and "motion" in msg:
                self.result["motion"] = msg["motion"]
        if self.stopped:
            if self.transition and self.transition.pulse and self.transition.issued:
                if "withdraw_end" in self.timing:
                    self.result["pulse_timing"] = self.transition.timing(
                        self.evidence,
                        self.stopped_mono_ns,
                        self.timing["withdraw_end"][0],
                    )
                elif (
                    self.evidence.first_zero_ns
                    and "pulse_timing" in self.result
                    and not self.evidence.target
                ):
                    self.result["pulse_timing"] = dict(
                        self.result["pulse_timing"],
                        first_zero_ns=self.evidence.first_zero_ns,
                    )
            if (
                self.resident
                and self.station.estop
                and not self.result.get("protected")
            ):
                self.result.update(
                    protected=True, withdrawal_error="Stop latched during withdrawal"
                )
            for row in rows:
                if row["kind"] == "uno" and row["ns"] > self.stopped + 50000000:
                    if "diagnostic_loss" in self.result:
                        self.result["zero_scan"] = row
                    self.withdrawn = (
                        row["ns"]
                        if row["pwm"] == 0
                        and max(row["tap_v"]) <= ZERO
                        and row.get("firmware_reported")
                        else 0
                    )
            if now >= self.until:
                valid: bool = bool(
                    self.withdrawn
                    and 0 <= time.time_ns() - self.withdrawn < LEASE_NS
                    and state["programmed"] == 0
                    and not state["duty"]
                    and not state["autonomous"]
                    and not state["fault"]
                    and state["endpoint"]
                    and (
                        (
                            self.result["reason"] != "completed"
                            and self.result.get("failure_kind") != NoMotion.code
                        )
                        or self.evidence.zero_ns == self.withdrawn
                    )
                )
                if self.handoff:
                    taps: list[float] = state["tap_v"]
                    valid = bool(
                        valid
                        and taps
                        and len(taps) == 2
                        and all(0 <= tap <= ZERO for tap in taps)
                        and abs(state["volts"]) <= ZERO
                    )
                    if not valid:
                        self.fail_handoff("Withdrawal zero unverified")
                self.result.update(
                    phase="idle", zero_ns=self.withdrawn if valid else None
                )
        if self.active and "route" in self.active.plan["request"]:
            self.result.update(
                confirmed_ns=self.evidence.confirmed, zero_ns=self.evidence.zero_ns
            )
            if self.result.get("drive", {}).get("station"):
                self.result["polarity_ns"] = self.evidence.polarity_ns
            # A detector result may arrive while polling, checking the
            # feedback or writing. Take it before sealing this reply. Never
            # overwrite earlier negative evidence or feed a row twice
            if collect and self.resident and action in ("run", "renew"):
                receipt["checked_camera"] = state["camera_timing"]
                receipt["checked_age_s"] = state["camera_age"]
                offset: int = len(batch["rows"])
                collect(state, batch)
                extra: list[Row] = batch["rows"][offset:]
                if rows is not batch["rows"]:
                    rows.extend(extra)
                if self.transition:
                    self.transition.observe(extra, time.time_ns())
                if self.depart:
                    self.departure_rows.extend(extra)
                    if len(self.departure_rows) > 256:
                        self.end("Departure input queue full", True)
                self.timing["reply_intake_ns"] = time.time_ns()
                if batch["overflow"]:
                    self.end("Feedback queue full", True)
            # Return only the new decision inputs. Full sensor rows stay on disk
            self.inputs.extend(
                r for r in rows if r["kind"] in ("station", "raw", "camera_fault")
            )
            if len(self.inputs) > 256:
                self.end("Decision input queue full", True)
            elif action == "run" or (
                action == "renew" and msg.get("session") == self.session
            ):
                reply["inputs"], self.inputs = self.inputs, []
        if self.ordinary:
            # Keep the raw ordered rows, branch checks, clocks, decisions
            # and support once. The full status repeats each joined scan
            receipt["state"] = {
                k: v for k, v in state.items() if k not in ("timer", "view", "feed")
            }
        self.timing["decision_end"] = counters()
        receipt.update(
            timing=self.timing,
            seq=self.seq,
            result=self.result.copy(),
            done=time.monotonic(),
        )
        self.overflow |= bool(full or batch["overflow"])
        self.seq += 1
        try:
            if not self.result.get("journal_error"):
                self.offer(receipt)
        except BaseException as exc:
            self.result.update(journal_error=repr(exc))
            cleanup: Cleanup = Cleanup()
            with cleanup.attempt("protect"):
                self.end("journal failure", True)
            with cleanup.attempt("journal close"):
                self.close()
            cleanup.finish()
            raise
        if self.stopped and now >= self.until:
            if self.handoff:
                self.station.finish_handoff()
                self.handoff = False
            self.close()
        return reply
