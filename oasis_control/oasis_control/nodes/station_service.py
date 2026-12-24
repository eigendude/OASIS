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

from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import observe
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train.vision import Progress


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
        self.stream: Progress = Progress()
        self.info: Progress = Progress()
        self.view: Row = {}
        self.camera: socket.socket
        self.images: socket.socket
        self.camera, self.images = socket.socketpair(type=socket.SOCK_DGRAM)
        self.camera.setblocking(False)
        self.images.setblocking(False)
        self.observer: BaseProcess = self.start_camera()
        self.restart: float = time.monotonic() + 10
        self.receipts: list[Row] = []

    def start_camera(self) -> BaseProcess:
        child: BaseProcess = get_context("spawn").Process(
            target=observe, args=(self.images, self.root / "cal"), daemon=True
        )
        child.start()
        return child

    def views(self) -> list[Row]:
        rows: list[Row] = []
        self.receipts = []
        for _ in range(16):
            try:
                packet: bytes = self.camera.recv(4096)
                received: int = time.time_ns()
                row: Row | None = self.decode(packet, received)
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
                rows.append(
                    {
                        "kind": "camera_fault",
                        "pipeline_valid": False,
                        "ns": time.time_ns(),
                    }
                )
                break
            if row is not None:
                rows.append(row)
        return rows

    def decode(self, packet: bytes, received: int) -> Row | None:
        msg: Row = json.loads(packet)
        if type(msg["source"]) is not int:
            raise ValueError("Invalid exposure clock")
        if msg["kind"] == "info":
            if msg["value"] != [True] or not self.info.observe(msg["source"], received):
                self.info.caught_up = 0
                return {
                    "kind": "camera_fault",
                    "ns": msg["source"],
                    "pipeline_valid": False,
                }
        if msg["kind"] != "shared":
            return None
        now: int = time.time_ns()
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
        self.view = fit if valid else {"kind": "station", "ns": ns}
        self.view["age_s"] = (now - ns) / 1e9
        self.view.update(
            clear=clear if valid else None,
            pipeline_valid=valid,
        )
        self.receipts.append(msg)
        return self.view

    def status(self) -> Row:
        m: StationManager = self.manager
        s: StationInput = self.station
        now: float = time.time()
        r = m.join.latest if m.join else None
        feed = m.feeder_sample
        return {
            "operation_version": 1,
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
            "camera_progress_ns": self.stream.caught_up,
            "camera_info_progress_ns": self.info.caught_up,
            "pending": False,
        }

    def tick(self) -> None:
        try:
            self.update()
        except BaseException:
            self.experiment.end("callback exception", True)
            self.station.release()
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
            self.stream = Progress()
            self.info = Progress()
            self.view = {}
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
        msg: Row = select_command([m for m, _ in requests], bool(e.trace))
        error: str = ""
        reply: Row = {}
        try:
            reply = e.tick(
                msg,
                self.status() if requests or e.trace else {},
                batch,
                self.receipts,
                start,
            )
        except (
            TypeError,
            KeyError,
            ValueError,
            RuntimeError,
            OverflowError,
            OSError,
        ) as exc:
            error = str(exc)
            e.end(error, True)
        if requests:
            reply.update(self.status())
            reply.update(e.result)
            reply.update(pending=bool(e.trace), error=error)
            for _, peer in requests:
                try:
                    self.commands.sendto(
                        json.dumps(reply, allow_nan=False).encode(), peer
                    )
                except (OSError, ValueError, TypeError):
                    pass

    def close(self) -> None:
        self.experiment.close()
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
