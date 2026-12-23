################################################################################
#
#  Copyright (C) 2026 Garrett Brown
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
import time
from dataclasses import asdict
from multiprocessing import get_context
from multiprocessing.process import BaseProcess
from pathlib import Path
from typing import TYPE_CHECKING

from oasis_control.measurement.optical import Optical
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import observe
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train.failures import Cleanup


if TYPE_CHECKING:
    from oasis_control.input.station_input import StationInput
    from oasis_control.lego_models.station_manager import StationManager


def select_command(requests: list[Row], busy: bool) -> Row:
    """Keep inspection off the writer queue, including during renewal."""
    commands: list[Row] = [
        m for m in requests if m.get("action") not in ("status", "park", "preview")
    ]
    if commands:
        return commands[0] if len(commands) == 1 else {"action": "stop"}
    if not busy:
        for request in requests:
            if request.get("action") == "preview":
                return request
    return {}


class StationService:
    def __init__(
        self, station: StationInput, manager: StationManager, root: Path
    ) -> None:
        if root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
            raise PermissionError("Expected a private Station directory")
        self.root: Path = root
        self.lock: int = os.open(root, os.O_RDONLY)
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.station: StationInput = station
        self.manager: StationManager = manager
        self.commands: socket.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        path: Path = root / "control.sock"
        path.unlink(missing_ok=True)
        self.commands.bind(str(path))
        self.commands.setblocking(False)
        self.experiment: Experiment = Experiment(root, station, manager)
        self.optical: Optical = Optical()
        self.view: Row = {}
        self.camera_timing: Row = {}
        self.camera: socket.socket
        self.images: socket.socket
        self.camera, self.images = socket.socketpair(type=socket.SOCK_DGRAM)
        self.camera.setblocking(False)
        self.images.setblocking(False)
        self.observer: BaseProcess = self.start_camera()
        self.restart: float = time.monotonic() + 10
        self.receipts: list[Row] = []
        self.info_time: float = 0
        self.state_time: float = 0
        self.mirror: bytes | None = None
        self.remaining: int = 0

    def start_camera(self) -> BaseProcess:
        child: BaseProcess = get_context("spawn").Process(
            target=observe, args=(self.images, self.root / "cal"), daemon=True
        )
        child.start()
        return child

    def published(self, topic: str) -> None:
        if self.manager._node.count_publishers(topic) == 1:
            self.state_time = time.monotonic()

    def sources_ready(self) -> bool:
        # Match the native reader's 215 ms source liveness budget
        now: float = time.monotonic()
        return all(
            0 <= now - t < 0.215 for t in (self.info_time, self.state_time)
        ) and self.manager.sources_ready(now)

    def views(self) -> list[Row]:
        rows: list[Row] = []
        self.receipts = []
        for _ in range(16):
            try:
                msg: Row = json.loads(self.camera.recv(4096))
            except BlockingIOError:
                break
            if msg["kind"] == "info" and msg["value"] == [True]:
                self.info_time = (
                    time.monotonic() - (time.time_ns() - msg["entry"]) / 1e9
                )
            if msg["kind"] != "shared":
                continue
            self.receipts.append(msg)
            now: int = time.time_ns()
            self.camera_timing = {
                key: msg.get(key)
                for key in (
                    "source",
                    "publish",
                    "receipt",
                    "entry",
                    "done",
                    "sequence",
                    "callback",
                )
            }
            self.camera_timing["owner"] = now
            ns: int = msg["source"]
            mm, clear, _ = msg["value"]
            valid: bool = clear is False and ns <= msg["receipt"] <= msg["done"] <= now
            self.view = self.optical.observe(
                ns, mm / 1000 if valid and mm is not None else None, now
            )
            # Join the observer callback and publisher counters with the
            # recorder by exposure. Sequence gaps alone cannot distinguish
            # network loss from samples superseded before decoding.
            self.view.update(sequence=msg.get("sequence"), callback=msg.get("callback"))
            rows.append(self.view)
        return rows

    def status(self) -> Row:
        m: StationManager = self.manager
        s: StationInput = self.station
        now: float = time.time()
        r = m.join.latest if m.join else None
        support: Row = (m.join.support if m.join else None) or {}
        feed = m.feeder_sample
        return {
            "operation_version": 1,
            "sources_ready": self.sources_ready(),
            "phase": "idle",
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
            "adc_age": now - m.traction_sample[0] if m.traction_sample else None,
            "missed_batches": m.join.missed if m.join else None,
            "feed_age": now - feed[0] if feed else None,
            "feed": asdict(feed[1]) if feed else None,
            "ff": [m.motor_ff1_count, m.motor_ff2_count],
            "fault": "Station alarm" if m.traction_alarm else "",
            "camera_age": (
                (time.time_ns() - self.view["ns"]) / 1e9 if self.view else None
            ),
            "view": self.view,
            "observer": self.observer.is_alive(),
            "pending": False,
        }

    def tick(self) -> None:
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

    def update(self) -> None:
        start: float = time.monotonic()
        self.manager.poll_measurements()
        batch: Row = self.manager.measurements(self.views())
        if (
            not self.observer.is_alive()
            and time.monotonic() > self.restart
            and not self.station.leased
        ):
            self.observer.join()
            self.optical = Optical()
            self.view = {}
            self.camera_timing = {}
            self.info_time = 0
            self.observer = self.start_camera()
            self.restart = time.monotonic() + 10
        requests: list[tuple[Row, str]] = []
        for _ in range(16):
            try:
                data, address = self.commands.recvfrom(16384)
            except BlockingIOError:
                break
            try:
                body: Row = json.loads(data)
                if isinstance(body, dict):
                    requests.append((body, address))
            except ValueError:
                continue
        # A return request can only shorten the current routine operation.
        # Never replace its fresh decision or change an unrelated session.
        e: Experiment = self.experiment
        for request, _ in requests:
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
        msg: Row = select_command([m for m, _ in requests], bool(e.trace))
        error: str = ""
        reply: Row = {}
        try:
            state: Row = self.status() if requests or e.trace or self.mirror else {}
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
            reply = e.tick(
                msg,
                state,
                batch,
                self.receipts,
                start,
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
        if requests:
            reply.update(self.status())
            reply.update(e.result)
            reply.update(pending=bool(e.trace), error=error)
            try:
                data_out: bytes = json.dumps(reply, allow_nan=False).encode()
            except (TypeError, ValueError):
                data_out = b'{"error":"Invalid owner evidence"}'
            for _, peer in requests:
                try:
                    self.commands.sendto(data_out, peer)
                except (OSError, ValueError, TypeError):
                    pass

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
        self.camera.close()
        self.images.close()
        self.commands.close()
        os.close(self.lock)
        cleanup.finish()
