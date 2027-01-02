################################################################################
#
#  Copyright (C) 2026-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station-local observation and status on the existing input callback group."""

from __future__ import annotations

import fcntl
import json
import os
import socket
import struct
import sys
import time
from dataclasses import asdict
from multiprocessing import get_context
from multiprocessing.process import BaseProcess
from pathlib import Path
from typing import TYPE_CHECKING

from oasis_control.cli.resident import serve
from oasis_control.measurement.support import Row
from oasis_control.nodes import station_frame
from oasis_control.nodes.station_capture import observe
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import cruise
from oasis_control.train.cpu_timing import OwnerProfile
from oasis_control.train.experiment import LEASE_NS
from oasis_control.train.failures import Cleanup
from oasis_control.train.fused import Fusion
from oasis_control.train.observations import ADMISSION_NS
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.production import configuration
from oasis_control.train.readiness import Readiness
from oasis_control.train.readiness import WithdrawalWake
from oasis_control.train.readiness import opportunity
from oasis_control.train.scheduling import Schedule
from oasis_control.train.scheduling import bind
from oasis_control.train.timing import OwnerTiming
from oasis_control.train.timing import counters
from oasis_control.train.vision import STALL_NS
from oasis_control.train.vision import Progress
from oasis_control.train.vision import advancing
from oasis_drivers.telemetrix.motor_window import writer_id

if TYPE_CHECKING:
    from oasis_control.input.station_input import StationInput
    from oasis_control.lego_models.station_manager import StationManager


def authorized(msg: Row, resident: bool, worker: int, pid: int) -> bool:
    """Only the managed child may submit a resident start or decision."""
    if msg.get("action") == "run":
        if "resident" in msg:
            return "foreground" not in msg and worker > 0 and pid == worker
        if msg.get("recording") == "operational":
            return msg.get("foreground") is True
    if resident and msg.get("action") == "renew":
        return worker > 0 and pid == worker
    return True


def select_command(requests: list[Row], busy: bool, session: int = 0) -> Row:
    """Keep inspection off the writer queue, including during renewal."""
    commands: list[Row] = [
        m
        for m in requests
        if m.get("action") not in ("status", "park", "preview")
        # Discard delayed console stops before checking for collisions
        # with another session's renewal. Keep unscoped and protective
        # stops on their original priority path.
        and not (
            m.get("action") == "stop"
            and "session" in m
            and not m.get("failed")
            and (not busy or m["session"] != session)
        )
    ]
    if len(commands) == 1:
        return commands[0]
    if commands:
        # An attendance failure can race its own outstanding renewal. A
        # collision always stops, retaining protection for the active client.
        for command in commands:
            if (
                command.get("action") == "stop"
                and command.get("failed")
                and command.get("session", session) == session
            ):
                return command
        return {"action": "stop"}
    if not busy:
        for request in requests:
            if request.get("action") == "preview":
                return request
    return {}


def survey_request(q: Row) -> bool:
    """Recognize the passive query including the transport's send epoch."""
    return (
        q.get("action") == "status"
        and q.get("pulse_preview") is True
        and q.keys() <= {"action", "pulse_preview", "sent"}
    )


PUBLICATION_LIMIT_NS: int = 215_000_000
PUBLICATION_LIMIT: float = PUBLICATION_LIMIT_NS / 1_000_000_000


class StationService:
    withdrawal_wake: WithdrawalWake | None = None
    profile: OwnerProfile | None = None
    inbox: station_frame.Inbox | None = None
    camera_tasks: int = 0
    camera_events: int = 0

    def __init__(
        self, station: StationInput, manager: StationManager, root: Path
    ) -> None:
        if root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
            raise PermissionError("Expected a private Station directory")
        self.root: Path = root
        self.lock: int = os.open(root, os.O_RDONLY)
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.station: StationInput = station
        from oasis_control.train.diagnostics import Diagnostics

        self.manager: StationManager = manager
        self.diagnostics: Diagnostics = Diagnostics()
        manager.diagnostics = self.diagnostics
        self.commands: socket.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        path: Path = root / "control.sock"
        path.unlink(missing_ok=True)
        self.worker: BaseProcess | None = None
        if os.environ.get("OASIS_TRAIN_ROUTES"):
            self.commands.setsockopt(
                socket.SOL_SOCKET, getattr(socket, "SO_PASSCRED"), 1
            )
        self.commands.bind(str(path))
        self.commands.setblocking(False)
        self.experiment: Experiment = Experiment(root, station, manager)
        self.fusion: Fusion = Fusion()
        if os.environ.get("OASIS_TRAIN_ROUTES"):
            from oasis_control.nodes.station_velocity import subscribe

            subscribe(manager._node, self.fusion, self.optical_idle)
        self.stream: Progress = Progress()
        self.info: Progress = Progress()
        self.view: Row = {}
        self.camera_timing: Row = {}
        self.camera: socket.socket
        self.images: socket.socket
        self.camera, self.images = socket.socketpair(type=socket.SOCK_DGRAM)
        self.camera.setblocking(False)
        self.images.setblocking(False)
        # Save the original mask for a replacement worker spawned by a
        # pinned owner. Leave DDS, the recorder and operator inputs intact.
        self.allowed: set[int] = set()
        if sys.platform == "linux" and "OASIS_STATION_OWNER_CPU" in os.environ:
            self.allowed = os.sched_getaffinity(0)
        self.observer: BaseProcess = self.start_camera()
        self.restart: float = time.monotonic() + 10
        self.receipts: list[Row] = []
        self.state_time_ns: int = 0
        self.publication: Row = {}
        self.info_timing: Row = {}
        self.state_gid: str = ""
        self.last_tick: float = 0
        self.last_period: float = 0
        self.frames: station_frame.FramePreview | None = None
        self.mirror: bytes | None = None
        self.remaining: int = 0
        if os.environ.get("OASIS_TRAIN_ROUTES"):
            if os.path.lexists(root / "resident-current.json") and os.path.lexists(
                root / "operation.pending"
            ):
                station.protect()
            self.worker = get_context("spawn").Process(
                target=serve, args=(root,), daemon=True
            )
            self.worker.start()
        self.readiness: Readiness | None = None
        self.schedule: Schedule | None = None
        self.timing: OwnerTiming | None = None
        if self.worker:
            # This process owns one Station. Complete cold setup before spin.
            configuration()
            self.timing = OwnerTiming()
            self.frames = station_frame.FramePreview(self)
            if os.environ.get("OASIS_STATION_CAMERA_WAKE") == "1":
                self.inbox = station_frame.Inbox()
            library: str | None = os.getenv("OASIS_STATION_SUPERVISOR")
            if library:
                if os.environ.get("OASIS_STATION_WITHDRAWAL_WAKE") == "1":
                    self.withdrawal_wake = WithdrawalWake()
                self.readiness = Readiness(
                    Path(library), self.commands, self.wake_owner
                )
            if self.allowed:
                bind(self.allowed, observer=False)
            if os.environ.get("OASIS_STATION_TIMING") == "1":
                self.schedule = Schedule()
                if os.getenv("OASIS_STATION_CPU_TIMING") == "1":
                    self.profile = OwnerProfile(
                        {
                            "adc": manager._scan,
                            "timer": manager._timer_receipt,
                            "meter": manager._meter,
                            "inputs": station.poll_inputs,
                            "button": station._read_input,
                            "scan": station._read_scan,
                            "timeout": station.check_command_timeout,
                            "estimate": self.fusion.estimate,
                            "support": self.fusion.status,
                            "direct": self.fusion.direct.receive,
                            "publish": getattr(manager._node, "_publish_state"),
                            "graph": manager._node.count_publishers,
                            "counts": manager.direct_issue,
                            "single": manager._sole_publisher,
                            "status": self.status,
                        }
                    )

    def next_input(self, now: int, due: int, notice: tuple[int, int]) -> int:
        normal: int = opportunity(now, round(self.last_tick * 1e9), due)
        wake: WithdrawalWake | None = self.withdrawal_wake
        if wake is None:
            return normal
        e: Experiment = self.experiment
        if wake.consumed == due:
            # Do not postpone zero verification by spending the extra turn
            # early. Only offer a follow-up after the writer released its
            # lease. No duty or fresh measurement is inferred from release.
            if (
                e.stopped
                and e.active is None
                and e.resident
                and e.ordinary
                and e.trace
                and not e.handoff
                and e.result.get("phase") == "withdrawal"
                and not self.station.leased
                and not self.station.manual_owner
                and not self.manager.motor_duty_cycle
                and self.worker
            ):
                return wake.verification(
                    now,
                    normal,
                    due,
                    notice,
                    self.commands,
                    self.worker.pid or 0,
                    e.session,
                )
            return due
        if not (
            e.resident
            and e.ordinary
            and e.trace
            and e.active
            and not e.stopped
            and not e.handoff
            and not e.transition
            and e.active.index > 0
            and "route" in e.active.plan["request"]
            and self.worker
        ):
            return normal
        return wake.next_turn(
            now,
            normal,
            due,
            notice,
            self.commands,
            self.worker.pid or 0,
            e.session,
            len(e.active.plan["commands"]) - 1,
        )

    def wake_owner(self) -> None:
        # EventsExecutor has no guard conditions. Wake a sleeping executor
        # once. before_wait examines the pending signal between callbacks
        # even if this task is queued behind ordinary subscriptions.
        executor = self.manager._node.executor
        if executor is not None:
            executor.create_task(lambda: None)

    def start_camera(self) -> BaseProcess:
        child: BaseProcess = get_context("spawn").Process(
            target=observe,
            args=(self.images, self.root / "cal", self.allowed),
            daemon=True,
        )
        child.start()
        return child

    def published(self, topic: str, source: int) -> None:
        # A graph query can block during discovery. Timestamp the actual
        # publish return before it, never grant the query time as fresh life.
        returned_ns: int = time.monotonic_ns()
        wall: int = time.time_ns()
        node = self.manager._node
        count: int = node.count_publishers(topic)
        if count == 1:
            self.state_time_ns = returned_ns
            # This local publisher lives for the node lifetime. Only resolve
            # its diagnostic label once, outside any drive.
            if not self.state_gid and not self.experiment.trace:
                endpoints = node.get_publishers_info_by_topic(topic)
                if len(endpoints) == 1:
                    self.state_gid = bytes(endpoints[0].endpoint_gid).hex()
        self.publication = {
            "topic": topic,
            "source": source,
            "publish_return": wall,
            "returned_mono": returned_ns / 1_000_000_000,
            "checked_mono": time.monotonic(),
            "count": count,
            "gid": self.state_gid,
        }

    def electrical_ready(self) -> bool:
        return self.electrical_issue() is None

    def electrical_issue(self, audit: Row | None = None) -> str | None:
        """Use the very counts that decided readiness, never resample them."""
        counts: Row | None = {} if audit is not None else None
        if counts is None:
            # Keep the fast rejection before any graph calls.
            expired: str | None = self.publication_issue(time.monotonic_ns())
            if expired:
                return expired
            issue: str | None = self.manager.direct_issue()
        else:
            issue = self.manager.direct_issue(counts)
        # Compare on the source clock. Subtracting binary64 uptime values
        # can admit a publication exactly at the excluded 215 ms boundary.
        now_ns: int = time.monotonic_ns()
        age_ns: int = now_ns - self.state_time_ns
        if audit is not None:
            audit.update(
                counts=counts,
                checked_mono=now_ns / 1_000_000_000,
                qualified_mono=self.state_time_ns / 1_000_000_000,
                age_s=age_ns / 1_000_000_000 if self.state_time_ns else None,
                limit_s=PUBLICATION_LIMIT,
            )
        return self.publication_issue(now_ns) or issue

    def publication_issue(self, now_ns: int) -> str | None:
        age_ns: int = now_ns - self.state_time_ns
        if not self.state_time_ns or not 0 <= age_ns < PUBLICATION_LIMIT_NS:
            if not self.state_time_ns:
                return "No qualified conductor state publication"
            return f"Qualified conductor state age {age_ns / 1_000_000:.3f} ms outside [0, 215)"
        return None

    def idle_intake(self) -> bool:
        """First-stage evaluation only at latched idle, never during a drive."""
        return bool(
            self.inbox is not None
            and self.inbox.remaining
            and self.station.estop
            and not self.station.leased
            and not self.station.manual_owner
            and not self.experiment.trace
            and not self.manager.motor_duty_cycle
        )

    def receive_early(self) -> None:
        # Executed by the owner. No command, electrical poll, timer advance
        # or publication. Let an adjacent CameraInfo share the wake with
        # one frame. Never wait for its pair or drain a backlog here.
        inbox = self.inbox
        if inbox is not None and inbox.remaining:
            self.camera_tasks += 1
            prior = inbox.count
            rows = len(inbox.rows)
            frames = len(inbox.receipts)
            self._receive(inbox, 1, late=False)
            if inbox.remaining and inbox.count > prior and len(inbox.rows) == rows:
                self._receive(inbox, 1, late=False)
            self.camera_events += len(inbox.receipts) - frames

    def views(self, *, late: bool = False) -> list[Row]:
        if late:
            batch = station_frame.Inbox(receipts=self.receipts)
        else:
            batch = self.inbox or station_frame.Inbox()
            if self.inbox is not None:
                self.inbox = station_frame.Inbox()
            self.receipts = batch.receipts
        self._receive(batch, batch.remaining, late=late)
        return batch.rows

    def _receive(self, batch: station_frame.Inbox, limit: int, *, late: bool) -> None:
        for _ in range(limit):
            try:
                # Include per-edge optical evidence and the common registration
                # key. Truncating a candidate list would invalidate the frame
                packet: bytes = self.camera.recv(65537)
                batch.count += 1
                if len(packet) > 65536:
                    raise ValueError("Oversized Station observation")
                received: int = time.time_ns()
                row: Row | None = self.decode(packet, received, late, batch.receipts)
            except BlockingIOError:
                break
            except (
                OSError,
                ValueError,
                TypeError,
                KeyError,
                OverflowError,
                RecursionError,
            ):
                # Isolate a damaged detector datagram from the writer
                self.stream.caught_up = 0
                batch.damaged = True
                batch.rows.append(
                    {
                        "kind": "camera_fault",
                        "pipeline_valid": False,
                        "ns": time.time_ns(),
                    }
                )
                break
            if row is not None:
                batch.rows.append(row)

    def decode(
        self,
        packet: bytes,
        received: int,
        late: bool,
        receipts: list[Row] | None = None,
    ) -> Row | None:
        msg: Row = json.loads(packet)
        if type(msg["source"]) is not int:
            raise ValueError("Invalid exposure clock")
        if msg["kind"] == "info":
            self.info_timing = dict(msg, owner=received)
            if msg["value"] != [True] or not self.info.observe(msg["source"], received):
                self.info.caught_up = 0
                return {
                    "kind": "camera_fault",
                    "ns": msg["source"],
                    "pipeline_valid": False,
                }
        if msg["kind"] != "shared":
            return None
        msg.update(owner_rx_ns=received, late=late)
        now: int = time.time_ns()
        timing: Row = {
            key: msg.get(key)
            for key in (
                "source",
                "publish",
                "receipt",
                "entry",
                "decoded_ns",
                "pixels_ns",
                "detected_ns",
                "cpu_ns",
                "entry_mono_ns",
                "done_mono_ns",
                "done",
                "gid",
                "counts",
                "sequence",
                "callback",
            )
        }
        timing.update(owner=now, owner_rx_ns=received)
        ns: int = msg["source"]
        mm, clear, _ = msg["value"]
        # A decoded clear track, an occupied image without a localizable
        # rear and an unusable packet have different control meaning
        fit: Row = msg.pop("fit")
        valid: bool = (
            type(clear) is bool
            and not (clear and mm is not None)
            and 0 < ns <= msg["receipt"] <= msg["done"] <= received
            and fit["ns"] == ns
            and fit["kind"] == "station"
            and fit.get("rear_m") == (mm / 1000 if mm is not None else None)
            and fit["quality"] != "timing"
            and self.stream.observe(ns, received)
        )
        # Keep rejected grid evidence out of the usable view. Preserve its
        # source identity and residuals in the same exposure's diagnostics.
        sample: Row = fit.get("contact") or {}
        if (
            not valid
            and isinstance(sample, dict)
            and sample.get("status") == "grid"
            and sample.get("native")
        ):
            timing["native_grid"] = dict(sample["grid"], **sample["native"])
        self.view = fit if valid else {"kind": "station", "ns": ns}
        self.view["age_s"] = (now - ns) / 1e9
        # Join the observer callback and publisher counters with the
        # recorder by exposure. Sequence gaps alone cannot distinguish
        # network loss from samples superseded before decoding.
        self.view.update(
            sequence=msg.get("sequence"),
            publisher=msg.get("gid"),
            receipt_ns=msg["receipt"],
            callback=msg.get("callback"),
            clear=clear if valid else None,
            pipeline_valid=valid,
        )
        trace: Schedule | None = getattr(self, "schedule", None)
        if trace and self.station.estop:
            trace.frame(
                timing,
                valid,
                bool((self.view.get("contact") or {}).get("s_m") is not None),
            )
        self.camera_timing = timing
        (self.receipts if receipts is None else receipts).append(msg)
        return self.view

    def collect(self, state: Row, batch: Row) -> None:
        """Append a bounded second intake to both the journal and decision."""
        extra: list[Row] = self.views(late=True)
        if extra:
            additional: Row = self.manager.measurements(extra)
            batch["rows"].extend(additional["rows"])
            batch["overflow"] |= additional["overflow"]
            state.update(view=self.view, camera_timing=self.camera_timing)
        if self.view:
            state["camera_age"] = (time.time_ns() - self.view["ns"]) / 1e9
        state["observer"] = self.observer.is_alive()
        state["camera_progress_ns"] = self.stream.caught_up
        state["camera_info_progress_ns"] = self.info.caught_up

    def optical_idle(self) -> bool:
        """Never repair optical history during a session or under power."""
        return bool(
            self.experiment.trace is None
            and not self.station.leased
            and not self.station.manual_owner
            and self.manager.motor_duty_cycle == 0
            and self.electrical_ready()
            and self.manager.join
            and self.manager.join.latest
            and self.manager.join.latest.programmed == 0
            and self.manager.join.latest.volts == 0
        )

    def evidence(self, audit: Row, state: Row) -> None:
        """Expand idle admission evidence only, never in a drive journal."""
        now: int = audit["checked_ns"]
        audit.update(
            publication=self.publication,
            latest=list(self.experiment.latest.values()),
            checks=self.experiment.checks,
            info=self.info_timing,
            image=self.camera_timing,
            progress_limit_ns=STALL_NS,
            catch_up_limit_ns=round(FRAME_GAP * 1e9),
            lease_limit_ns=LEASE_NS,
            stripe_limit_ns=ADMISSION_NS,
            electrical={},
            required_publishers=1,
            adc_age_s=state["adc_age"],
            feed_age_s=state["feed_age"],
            sources_ready=state["sources_ready"],
            electrical_issue=state["electrical_issue"],
        )
        for name in ("camera_progress_ns", "camera_info_progress_ns"):
            stamp: int = state[name]
            audit[name] = stamp
            audit[name + "_age"] = now - stamp if stamp else None
        for name in ("info", "image"):
            t: Row = audit[name]
            audit[name + "_age_ns"] = now - t["source"] if t else None
            audit[name + "_receipt_age_ns"] = now - t["receipt"] if t else None
        for key, (topic, count) in audit["counts"].items():
            row: Row = {"topic": topic, "count": count}
            item = self.manager.received.get(int(key))
            if item:
                source, owner, meta = item
                row.update(
                    source=source,
                    publish=meta["source_timestamp"],
                    receipt=meta.get("received_timestamp"),
                    owner=owner,
                    age_ns=now - source,
                    receipt_age_ns=(
                        now - meta["received_timestamp"]
                        if meta.get("received_timestamp")
                        else None
                    ),
                    gid=writer_id(meta.get("publisher_gid")).hex(),
                    sequence=meta.get("publication_sequence_number"),
                )
            audit["electrical"][key] = row

    def status(self, audit: Row | None = None) -> Row:
        m: StationManager = self.manager
        s: StationInput = self.station
        r = m.join.latest if m.join else None
        support: Row = (m.join.support if m.join else None) or {}
        feed = m.feeder_sample
        issue: str | None = self.electrical_issue(audit)
        electrical: bool = issue is None
        result: Row = {
            "operation_version": 3,
            "diagnostics": {
                "dropped": self.diagnostics.dropped,
                "failed": self.diagnostics.failed,
                "error": self.diagnostics.error,
            },
            "resident_available": bool(self.worker and self.worker.is_alive()),
            "stop_channel": s.channel.status() if s.channel else None,
            "recording_ready": (
                electrical and m.sources_ready(time.monotonic())
                if self.experiment.trace and not self.experiment.ordinary
                else None
            ),
            "phase": "idle",
            "fused": self.fusion.snapshot(),
            "last_fusion_conflict": self.fusion.last_conflict,
            "manual_owner": s.manual_owner,
            "autonomous": s.leased,
            "supervisor": s.supervisor,
            "estop": s.estop,
            "cruise": s.hold_speed,
            "child": s.kid_mode,
            "park": s.parking,
            "duty": m.motor_duty_cycle,
            "endpoint": m.single_writer,
            "programmed": r.programmed if r else None,
            "firmware_direction": (
                ("reverse" if r.snapshot[9] & 0x1000 else "forward")
                if r and r.snapshot
                else None
            ),
            "volts": r.volts if r else None,
            "supply_v": r.supply_v if r else None,
            "timer": r.snapshot if r else None,
            "tap_v": (
                support.get("tap_v")
                if r
                and support.get("snapshot") == r.snapshot
                and support.get("firmware_reported")
                else None
            ),
            "camera_timing": self.camera_timing,
            "missed_batches": m.join.missed if m.join else None,
            "feed": asdict(feed[1]) if feed else None,
            "ff": [m.motor_ff1_count, m.motor_ff2_count],
            "fault": "Station alarm" if m.traction_alarm else "",
            "view": self.view,
            "observer": self.observer.is_alive(),
            "camera_progress_ns": self.stream.caught_up,
            "camera_info_progress_ns": self.info.caught_up,
            "pending": False,
        }
        # Graph, supervisor and worker checks may block. Seal ages after all
        # of them. A later clock read may withdraw readiness, never renew it.
        checked: int = time.time_ns()
        now: float = checked / 1_000_000_000
        if audit is not None:
            audit["checked_ns"] = checked
        if electrical:
            issue = self.publication_issue(time.monotonic_ns())
            electrical = issue is None
        if not electrical and result["recording_ready"] is not None:
            result["recording_ready"] = False
        result.update(
            electrical_ready=electrical,
            electrical_issue=issue,
            sources_ready=electrical and advancing(self.info.caught_up, checked),
            adc_age=now - m.traction_sample[0] if m.traction_sample else None,
            feed_age=now - feed[0] if feed else None,
            camera_age=(checked - self.view["ns"]) / 1e9 if self.view else None,
        )
        return result

    def tick(self) -> None:
        if self.profile:
            self.profile.checkpoint(self.station.estop and not self.experiment.trace)
        try:
            self.update()
        except BaseException:
            cleanup: Cleanup = Cleanup()
            with cleanup.attempt("protect"):
                self.experiment.end("callback exception", True)
            with cleanup.attempt("release"):
                self.station.release()
            cleanup.finish()
            raise
        finally:
            if self.profile:
                self.profile.checkpoint(
                    self.station.estop and not self.experiment.trace
                )

    def update(self) -> None:
        cpu: int = time.thread_time_ns()
        entry_ns: int = time.time_ns()
        start: float = time.monotonic()
        previous_tick: float = self.last_tick
        self.last_tick = start
        entry: tuple[int, ...] = (
            counters() if self.timing or self.experiment.trace else ()
        )
        trace: Schedule | None = getattr(self, "schedule", None)
        if trace and (not self.station.estop or self.experiment.trace):
            trace = None
        self.manager.poll_measurements()
        measuring: bool = bool(trace or self.experiment.trace)
        polled: tuple[int, ...] = counters() if measuring else ()
        batch: Row = self.manager.measurements(self.views())
        viewed: tuple[int, ...] = counters() if measuring else ()
        if (
            not self.observer.is_alive()
            and time.monotonic() > self.restart
            and not self.station.leased
        ):
            self.observer.join()
            self.stream = Progress()
            self.info = Progress()
            self.info_timing = {}
            self.view = {}
            self.camera_timing = {}
            self.observer = self.start_camera()
            self.restart = time.monotonic() + 10
        e: Experiment = self.experiment
        worker: int = (
            (self.worker.pid or 0) if self.worker and self.worker.is_alive() else 0
        )
        if e.resident and e.trace and not worker:
            e.end("Resident worker exited", True)
        arrivals: list[int] = []
        requests: list[tuple[Row, str]] = []
        for _ in range(16):
            try:
                pid: int = 0
                if self.worker:
                    data, control, _, address = self.commands.recvmsg(
                        16384, socket.CMSG_SPACE(12)
                    )
                    if measuring:
                        arrivals.append(time.monotonic_ns())
                    for level, kind, credentials in control:
                        if level == socket.SOL_SOCKET and kind == getattr(
                            socket, "SCM_CREDENTIALS"
                        ):
                            pid = struct.unpack("3i", credentials)[0]
                else:
                    data, address = self.commands.recvfrom(16384)
            except BlockingIOError:
                break
            try:
                body: Row = json.loads(data)
                if isinstance(body, dict) and authorized(
                    body, bool(e.resident and e.trace), worker, pid
                ):
                    requests.append((body, address))
            except ValueError:
                continue
        watcher: Readiness | None = getattr(self, "readiness", None)
        notice: tuple[int, int] | None = watcher.drained() if watcher else None
        # A return request can only shorten the current routine operation.
        # Never replace its fresh decision or change an unrelated session.
        for request, _ in requests:
            if request.get("action") == "park" and request.get("current_drive"):
                if not e.trace:
                    # Cancel any uncommitted preview, including Aux setup
                    e.generation += 1
                elif e.active and e.result.get("drive"):
                    e.result["return_requested"] = True
                    if e.active.index == 0:
                        e.end("operator cancellation")
            if (
                request.get("action") == "park"
                and e.active
                and e.result.get("operation")
                and request.get("session") == e.session
            ):
                e.result["return_requested"] = True
        # A passive, bounded local diagnostic copy. Only Linux autobound
        # return addresses qualify. It can neither request nor renew a lease
        for query, address in requests:
            if (
                query == {"action": "status", "sample_batches": True}
                and isinstance(address, bytes)
                and address.startswith(b"\0")
                and len(address) == 6
            ):
                self.mirror = address
                self.remaining = 600
        msg: Row = select_command([m for m, _ in requests], bool(e.trace), e.session)
        frames: station_frame.FramePreview | None = getattr(self, "frames", None)
        waiting: tuple[Row, str] | None = None
        if frames is not None:
            if frames.pending and (
                msg or e.trace or any(q.get("action") != "status" for q, _ in requests)
            ):
                frames.cancel("Another operation superseded frame preview")
            if not e.trace:
                for q, address in requests:
                    if station_frame.mode(q) and (
                        q is msg or (not msg and q.get("action") == "status")
                    ):
                        waiting = q, address
                        requests.remove(waiting)
                        if q is msg:
                            msg = {}
                        break
        # A matching foreground status carries attendance during the
        # interlocked tail. It can never renew a drive
        if e.handoff and not msg:
            for request, _ in requests:
                if (
                    request.get("action") == "status"
                    and request.get("session") == e.session
                ):
                    msg = request
                    break
        error: str = ""
        reply: Row = {}
        state: Row = {}
        audit: Row | None = None
        try:
            key: str = str(msg.get("drive", ""))
            fixed: bool = cruise.fixed(key)
            # Status packets never enter select_command. A passive
            # acquisition request can opt into the bounded history only.
            collecting: bool = (
                not msg and not e.trace and any(survey_request(q) for q, _ in requests)
            )
            pulse_preview: bool = collecting or key.startswith(
                ("drive-j1-", "drive-station-")
            )
            direct: bool = (
                pulse_preview
                or fixed
                or "-p1-g" in key
                or (key.startswith("drive-v1-") and "-trial" in key)
            )
            global_preview: bool = collecting or (
                msg.get("action") == "preview" and direct
            )
            active_drive: Row = e.result.get("drive", {})
            departing: bool = bool(
                worker
                and e.trace
                and "departure_s" in active_drive
                and e.result.get("leg") in ("origin", "depart")
            )
            global_run: bool = bool(
                worker
                and e.trace
                and (
                    departing
                    or active_drive.get("station")
                    or active_drive.get("entry")
                    or (
                        active_drive.get("global_departure")
                        and e.result.get("leg") != "cruise"
                    )
                )
            )
            global_start: bool = msg.get("action") == "run" and direct
            if (global_preview and not e.trace) or global_run or global_start:
                # Keep two graph ticks of overlap during launch. The
                # subscription persists, the direct history expires.
                seconds: int = (
                    2
                    if departing
                    or fixed
                    or pulse_preview
                    or active_drive.get("station")
                    else 90
                )
                self.fusion.direct.until = max(
                    self.fusion.direct.until, time.time_ns() + seconds * 1_000_000_000
                )
            if not e.trace and (collecting or msg.get("action") == "preview"):
                audit = {
                    "entry": entry,
                    "period_s": start - previous_tick,
                    "after_poll": counters(),
                    "blocks": sys.getallocatedblocks(),
                    "before": {},
                }
            status_start: int = time.monotonic_ns() if measuring else 0
            state = (
                self.status(audit["before"] if audit else None)
                if requests or e.trace or self.mirror
                else {}
            )
            status_end: int = time.monotonic_ns() if measuring else 0
            if global_run or global_start or global_preview:
                state["direct"] = self.fusion.direct.snapshot(
                    time.time_ns(),
                    modulo=departing
                    or fixed
                    or pulse_preview
                    or bool(active_drive.get("station")),
                )
            updates: Row = self.fusion.drain()
            if worker and e.trace and e.result.get("drive", {}).get("speed_m_s"):
                state["tracker_trace"] = updates
            if self.mirror:
                if (
                    msg
                    or e.trace
                    or state["manual_owner"]
                    or state["autonomous"]
                    or state["duty"]
                    or state["estop"]
                    or not self.remaining
                ):
                    self.mirror = None
                else:
                    self.sample(state, batch, start)
            if e.trace and entry and self.timing:
                e.interval = self.timing.interval(entry)
                e.interval.update(
                    rail_and_meter=polled,
                    camera_batch=viewed,
                    recvmsg_ns=arrivals,
                    socket_notice_ns=notice,
                    status_begin_ns=status_start,
                    status_end_ns=status_end,
                )
            reply = e.tick(
                msg,
                state,
                batch,
                self.receipts,
                start,
                self.collect,
            )
        except (
            TypeError,
            KeyError,
            ValueError,
            RuntimeError,
            BufferError,
            OverflowError,
            OSError,
        ) as exc:
            error = str(exc) or repr(exc)
            cleanup: Cleanup = Cleanup()
            with cleanup.attempt("protect"):
                e.end(error, True)
            cleanup.finish()
            if cleanup.errors:
                raise
            error = " | ".join([error, *getattr(exc, "__notes__", [])])
        evaluated: int = time.monotonic_ns() if trace else 0
        if frames is not None and not e.trace:
            self.last_period = start - previous_tick
            if error:
                frames.cancel(error)
            if waiting:
                if error:
                    frames.refuse(waiting[1], error)
                else:
                    frames.offer(*waiting, cpu, entry_ns)
            if frames.pending and (
                not waiting or frames.pending.audit["mode"] in ("prepared", "poll")
            ):
                frames.advance(cpu, entry_ns, "timer", batch)
        if requests:
            if msg.get("action") == "preview" and msg.get("resident_preview"):
                try:
                    if audit:
                        audit["graph_start_ns"] = time.time_ns()
                    reply["stop_path"] = self.station.stop_path(0).status()
                    if audit:
                        audit["graph_end_ns"] = time.time_ns()
                except RuntimeError as exc:
                    error = str(exc)
            if "direct" in state:
                reply["direct"] = state["direct"]
            if audit and collecting:
                self.collect(state, batch)
            reply.update(self.status(audit))
            if audit:
                audit["second_status_ns"] = time.time_ns()
                self.evidence(audit, reply)
                audit.update(
                    after_preview=counters(),
                    blocks_after=sys.getallocatedblocks(),
                    collections=list(self.timing.events) if self.timing else [],
                    decision_ns=state.get("screen_ns"),
                )
                reply["source_evidence"] = audit
            reply.update(e.result)
            if any(r.get("action") == "status" for r, _ in requests):
                try:
                    reply["configuration"] = configuration()
                except (KeyError, OSError, TypeError, ValueError) as exc:
                    reply["configuration"] = {"unavailable": str(exc)}
            if (
                trace
                and not e.trace
                and self.station.estop
                and len(requests) == 1
                and requests[0][0].get("action") == "status"
                and requests[0][0].get("schedule") is True
                and requests[0][0].keys() == {"action", "schedule", "sent"}
            ):
                reply["schedule"] = trace.snapshot()
                if self.inbox is not None:
                    reply["schedule"]["camera_wake"] = [
                        self.camera_tasks,
                        self.camera_events,
                    ]
                if self.profile:
                    self.profile.begin()
                    reply["owner_cpu"] = self.profile.snapshot()
            if (
                trace
                and not e.trace
                and self.station.estop
                and len(requests) == 1
                and requests[0][0].get("action") == "status"
                and requests[0][0].get("dispatch_timing") is True
                and requests[0][0].keys() == {"action", "dispatch_timing", "sent"}
            ):
                # Observe this inert request through the idle evidence pass.
                # No Sequence, lease, permissions or output path here.
                reply["dispatch_timing"] = {
                    "entry": entry,
                    "electrical": polled,
                    "camera": viewed,
                    "recvmsg_ns": arrivals,
                    "socket_notice_ns": notice,
                    "status_begin_ns": status_start,
                    "status_end_ns": status_end,
                    "evaluated_ns": evaluated,
                    "done": counters(),
                }
            if e.resident and "drive_start" in e.result:
                finish: float = (
                    e.stopped_mono_ns / 1e9 if e.stopped else time.monotonic()
                )
                reply.update(elapsed_s=max(0.0, finish - e.result["drive_start"]))
            if e.resident and "route_deadline" in e.result:
                reply.update(
                    remaining_s=(
                        max(0.0, e.result["route_deadline"] - time.monotonic())
                        if e.active
                        else 0.0
                    ),
                    evidence=str(self.root / str(e.session)),
                )
            reply.update(pending=bool(e.trace), error=error)
            if e.resident and "inputs" in reply:
                reply["delivery"] = {"encode_ns": time.time_ns()}
            try:
                data_out: bytes = (
                    station_frame.encode(reply, audit, cpu)
                    if audit
                    else json.dumps(reply, allow_nan=False).encode()
                )
            except (TypeError, ValueError):
                data_out = b'{"error":"Invalid owner evidence"}'
            for _, peer in requests:
                try:
                    self.commands.sendto(data_out, peer)
                except (OSError, ValueError, TypeError):
                    pass

        if frames is not None and self.inbox is not None:
            frames.arm_idle()
        if trace and not e.trace:
            trace.cycle(
                entry_ns, entry, polled, viewed, counters(), self.view.get("ns", 0)
            )
        if self.timing and e.trace:
            self.timing.returned = counters()

    def sample(self, state: Row, batch: Row, start: float) -> None:
        """Copy an idle tick before its queues are consumed. Never wait."""
        assert self.mirror
        manager: StationManager = self.manager
        packet: Row = {
            "remaining": self.remaining,
            "start": start,
            "state": state,
            "batch": batch,
            "views": self.receipts,
            "generation": self.experiment.generation,
            "interlock": self.station.interlock_generation,
            "meters": list(manager.meters),
            "branch_checks": list(manager.branch_checks),
            "raw_volts": list(manager.raw_volts),
            "scan_count": len(manager.scans),
            "pair_count": len(manager.pairs),
        }
        try:
            self.commands.sendto(
                json.dumps(packet, allow_nan=False, separators=(",", ":")).encode(),
                self.mirror,
            )
            self.remaining -= 1
        except (OSError, TypeError, ValueError):
            self.mirror = None

    def close(self) -> None:
        cleanup: Cleanup = Cleanup()
        if self.frames:
            self.frames.cancel("Owner closing")
            self.frames.notify.close()
        with cleanup.attempt("owner closure"):
            self.experiment.close()
        with cleanup.attempt("local release"):
            self.station.release()
        try:
            self.camera.send(b"")
        except OSError:
            pass
        self.observer.join(2)
        if self.observer.is_alive():
            self.observer.terminate()
        if self.worker:
            self.worker.terminate()
            self.worker.join(2)
        if self.profile:
            self.profile.close()
        if self.timing:
            self.timing.close()
        self.diagnostics.close()
        self.camera.close()
        self.images.close()
        if self.readiness:
            self.readiness.close()
        self.commands.close()
        os.close(self.lock)
        cleanup.finish()
