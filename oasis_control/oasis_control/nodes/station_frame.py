# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Single-use passive frame rendezvous. No commands, leases or retries."""

from __future__ import annotations

import json
import select
import socket
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from dataclasses import field
from typing import TYPE_CHECKING
from typing import Any

from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import feasibility
from oasis_control.train.experiment import Evidence
from oasis_control.train.operation import check_files


if TYPE_CHECKING:
    from oasis_control.nodes.station_service import StationService


LIMIT: float = 0.25
SHADOW: str = "drive-j1-forward-59-150-trial"
MODES: tuple[str, ...] = ("poll", "event", "prepared", "combined")


def mode(q: Row) -> str:
    """No request from the wire can opt an active transaction into a wait."""
    if (
        q.get("action") == "status"
        and q.get("shadow") in MODES
        and q.keys() == {"action", "shadow", "sent"}
    ):
        return str(q["shadow"])
    if (
        q.get("action") == "preview"
        and q.get("resident_preview") is True
        and q.get("next_frame") is True
        and q.keys()
        == {"action", "drive", "resident_preview", "next_frame", "digest", "sent"}
        and isinstance(q["drive"], str)
        and (
            q["drive"].startswith(("drive-j1-", "drive-station-"))
            or cruise.fixed(q["drive"])
        )
    ):
        return "combined"
    return ""


@dataclass
class Pending:
    query: Row
    address: str
    generation: int
    interlock: int
    supervisor: str
    latched: bool
    source: int
    plan: Row | None
    audit: Row

    def expired(self) -> bool:
        return not 0 <= time.monotonic() - self.query["sent"] < LIMIT


class Wake:
    """Only the serialized owner reads the socket or touches Station state."""

    def __init__(self, camera: socket.socket, trigger: Callable[[], None]) -> None:
        self.camera = camera
        self.trigger = trigger
        self.request = threading.Event()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.thread.start()

    def watch(self) -> None:
        while self.request.wait():
            self.request.clear()
            if self.stop.is_set():
                return
            try:
                select.select([self.camera], [], [], LIMIT)
                if not self.stop.is_set():
                    self.trigger()
            except (OSError, RuntimeError, ValueError):
                return  # The ordinary timer still enforces expiration.

    def close(self) -> None:
        self.stop.set()
        self.request.set()
        self.thread.join(timeout=0.5)


def encode(reply: Row, audit: Row | None, cpu: int) -> bytes:
    """Serialize once. Append actual completion to the same datagram."""
    if audit is not None:
        audit["encode_ns"] = time.time_ns()
        audit["encode_mono_ns"] = time.monotonic_ns()
    data: bytes = json.dumps(reply, allow_nan=False, separators=(",", ":")).encode()
    if audit is None:
        return data
    end: int = time.time_ns()
    wire: dict[str, Any] = {
        "payload_encoded_ns": end,
        "encoded_mono_ns": time.monotonic_ns(),
        "owner_cpu_ns": time.thread_time_ns() - cpu,
        "payload_bytes": len(data),
    }
    return data[:-1] + b',"preview_wire":' + json.dumps(wire).encode() + b"}"


@dataclass
class Inbox:
    """One normal intake budget, including any packets decoded between ticks."""

    rows: list[Row] = field(default_factory=list)
    receipts: list[Row] = field(default_factory=list)
    count: int = 0
    damaged: bool = False

    @property
    def remaining(self) -> int:
        return 0 if self.damaged else 16 - self.count


class FramePreview:
    """One idle query, one newly delivered picture, one independent screen."""

    def __init__(self, service: StationService) -> None:
        self.service = service
        self.pending: Pending | None = None
        self.notify = Wake(service.camera, self.schedule)

    armed: bool = False

    def arm_idle(self) -> None:
        if not self.armed and self.pending is None and self.service.idle_intake():
            self.armed = True
            self.notify.request.set()

    def schedule(self) -> None:
        # Station's single-threaded EventsExecutor rejects guard conditions.
        # The node is attached after construction. Never spin or evaluate
        # on the socket thread. The normal timer covers shutdown races.
        executor = self.service.manager._node.executor
        if executor is not None:
            executor.create_task(self.wake)

    def refuse(self, address: str, reason: str) -> None:
        try:
            self.service.commands.sendto(
                json.dumps({"error": reason}).encode(), address
            )
        except OSError:
            pass

    def cancel(self, reason: str) -> None:
        if self.pending:
            self.refuse(self.pending.address, reason)
            self.pending = None

    def offer(self, query: Row, address: str, cpu: int, entry_ns: int) -> None:
        service = self.service
        owner = service.experiment
        pad = service.station
        shadow: bool = query["action"] == "status"
        scheme: str = mode(query)
        try:
            if (
                not scheme
                or self.pending
                or owner.trace
                or pad.estop != shadow
                or pad.leased
                or pad.manual_owner
                or service.manager.motor_duty_cycle
                or not service.manager.join
                or not service.manager.join.latest
                or service.manager.join.latest.programmed != 0
                or service.manager.join.latest.volts != 0
            ):
                raise ValueError("Need exclusive idle frame preview at zero")
            audit: Row = {
                "mode": scheme,
                "shadow": shadow,
                "requested_mono": query["sent"],
                "entry_ns": entry_ns,
                "before": {},
                "prepare_ns": time.time_ns(),
            }
            plan: Row | None = None
            if scheme in ("prepared", "combined"):
                key: str = SHADOW if shadow else query["drive"]
                digest: str = (
                    cruise.digest(cruise.itinerary(service.root, key))
                    if shadow
                    else query["digest"]
                )
                plan = owner.prepare_preview(key, digest)
            source: int = service.view.get("ns", 0)
            supervisor: str = pad.supervisor
            if not shadow and not supervisor:
                raise ValueError("Need live neutral supervisor")
            audit.update(
                watermark_ns=source,
                armed_ns=time.time_ns(),
                arm_cpu_ns=time.thread_time_ns() - cpu,
            )
            pending = Pending(
                query,
                address,
                owner.generation,
                pad.interlock_generation,
                supervisor,
                pad.estop,
                source,
                plan,
                audit,
            )
            if pending.expired():
                raise ValueError("Expired frame preparation")
            self.pending = pending
            service.fusion.direct.until = max(
                service.fusion.direct.until, time.time_ns() + 2_000_000_000
            )
            if scheme in ("event", "combined"):
                self.notify.request.set()
        except (
            ValueError,
            RuntimeError,
            OSError,
            KeyError,
            TypeError,
            OverflowError,
        ) as exc:
            self.refuse(address, str(exc) or repr(exc))

    def wake(self) -> None:
        # spin_station serializes this task with the input timer.
        # Never take commands, poll actuators or advance an experiment here.
        p = self.pending
        if self.armed:
            self.armed = False
            if p is None:
                s = self.service
                if not s.idle_intake():
                    return
                try:
                    if select.select([s.commands], [], [], 0)[0]:
                        return
                except (ValueError, OSError):
                    return  # Leave intake to the normal timer.
                s.receive_early()
                self.arm_idle()
                return
        # Never use a queued wake for a timer-only preview.
        if p is None or p.audit["mode"] not in ("event", "combined"):
            return
        service = self.service
        if (
            service.experiment.trace
            or service.station.leased
            or service.station.manual_owner
        ):
            self.cancel("Frame preview interrupted")
            return
        if select.select([service.commands], [], [], 0)[0]:
            # Commands, including a queued stop, belong to the input timer.
            return
        cpu = time.thread_time_ns()
        wall = time.time_ns()
        batch: Row = {"rows": [], "overflow": False}
        try:
            # collect publishes the same bounded measurement batch as the
            # timer. Join all delivered electrical rows before inspecting
            # the picture. Do not clear pending branch checks or raw queues.
            service.collect({}, batch)
            service.experiment.observe_sources(batch["rows"])
            checks = service.manager.branch_checks
            if batch["overflow"] or len(checks) == checks.maxlen:
                raise ValueError("Frame preview measurement overflow")
            if checks and service.view.get("ns", 0) != p.source:
                service.experiment.checks.extend(checks)
            p.audit["queued_measurements"] = len(batch["rows"])
            p.audit["branch_checks"] = len(checks)
            self.advance(cpu, wall, "task", batch)
        except (
            RuntimeError,
            ValueError,
            KeyError,
            OSError,
            TypeError,
            OverflowError,
        ) as exc:
            self.cancel(str(exc) or repr(exc))

    def advance(self, cpu: int, wall: int, origin: str, batch: Row) -> None:
        p = self.pending
        if p is None:
            return
        s = self.service
        owner = s.experiment
        pad = s.station
        a = p.audit
        try:
            if (
                p.expired()
                or owner.trace
                or owner.generation != p.generation
                or pad.estop != p.latched
                or pad.interlock_generation != p.interlock
                or pad.manual_owner
                or pad.leased
                or pad.supervisor != p.supervisor
            ):
                raise ValueError("Expired or superseded frame preview")
            if a["mode"] in ("combined", "event"):
                if s.view.get("ns", 0) == p.source and not any(
                    r.get("kind") in ("station", "camera_fault") for r in batch["rows"]
                ):
                    self.notify.request.set()
                    return
                if (
                    s.view.get("ns", 0) <= p.source
                    or not s.view.get("pipeline_valid")
                    or s.camera_timing.get("done", 0) <= a["entry_ns"]
                    or any(r.get("kind") == "camera_fault" for r in batch["rows"])
                ):
                    raise ValueError("No new valid Station exposure at wake")
            # Remove before any evaluation. There is no retry path.
            self.pending = None
            a.update(
                wake_ns=wall,
                wake=origin,
                wake_mono_ns=time.monotonic_ns(),
                period_s=s.last_period,
                query_cpu_ns=time.thread_time_ns() - cpu,
            )
            reply = self.evaluate(p, batch)
            if p.expired():
                raise ValueError("Frame preview deadline exceeded")
            data = encode(reply, a, cpu)
            if len(data) > 65536:
                raise ValueError("Oversized frame preview")
            s.commands.sendto(data, p.address)
        except (
            ValueError,
            RuntimeError,
            OSError,
            KeyError,
            TypeError,
            OverflowError,
            BufferError,
        ) as exc:
            self.pending = None
            self.refuse(p.address, str(exc) or repr(exc))

    def evaluate(self, p: Pending, batch: Row) -> Row:
        """Sharing ends at inspection. A latched shadow never gets a stop channel or a plan."""
        s = self.service
        e = s.experiment
        a = p.audit
        state = s.status(a["before"])
        state["direct"] = s.fusion.direct.snapshot(time.time_ns(), modulo=True)
        a["status_ns"] = time.time_ns()
        if (
            state["estop"] != p.latched
            or state["supervisor"] != p.supervisor
            or state["programmed"] != 0
            or state["volts"] != 0
            or state["duty"]
            or state["manual_owner"]
            or state["autonomous"]
            or not state["electrical_ready"]
        ):
            raise ValueError("Lost verified preview idle")
        reply: Row = {"generation": e.generation, "direct": state["direct"]}

        def intake() -> None:
            s.collect(state, batch)

        if a["shadow"]:
            if not p.latched or not (s.root / "estop").exists():
                raise ValueError("Shadow requires latched stop")
            plan = p.plan
            if plan is None:
                plan = e.prepare_preview(
                    SHADOW, cruise.digest(cruise.itinerary(s.root, SHADOW))
                )
            else:
                check_files(s.root, plan["request"])
                if (
                    cruise.digest(cruise.limits(s.root))
                    != plan["request"]["drive"]["limits"]
                ):
                    raise ValueError("Changed shadow limits")
            if plan["issues"]:
                raise ValueError("Shadow installation issue")
            intake()
            state["screen_ns"] = time.time_ns()
            screen = feasibility.evaluate(
                state, plan["request"]["drive"], state["screen_ns"]
            )
            proof = Evidence(plan["request"]["stops"])
            if state["firmware_direction"] == "reverse":
                proof.direction = -1
            e.verify_zero(proof)
            reply.update(
                shadow=True,
                ready=False,
                blocked="Station E-stop latched",
                shadow_plan=plan,
                shadow_screen=screen["status"],
            )
        else:
            if p.plan is None or p.query["action"] != "preview" or p.latched:
                raise ValueError("Invalid synchronized preview")
            state["_prepared_preview"] = p.plan
            reply["plan"] = e.describe(p.query, state, intake)
        a["decision_ns"] = state.get("screen_ns") or time.time_ns()
        a["decision_done_ns"] = time.time_ns()
        a["graph_start_ns"] = time.time_ns()
        if a["shadow"]:
            a["connections"] = s.station._connections()
        else:
            reply["stop_path"] = s.station.stop_path(0).status()
        a["graph_end_ns"] = time.time_ns()
        reply.update(s.status(a))
        a["second_status_ns"] = time.time_ns()
        if (
            reply["view"].get("ns") != state["view"].get("ns")
            or reply["supervisor"] != p.supervisor
            or reply["estop"] != p.latched
            or e.generation != p.generation
            or s.station.interlock_generation != p.interlock
        ):
            raise ValueError("Frame or supervisor changed during preview")
        s.evidence(a, reply)
        reply.update(source_evidence=a, pending=False, error="")
        return reply
