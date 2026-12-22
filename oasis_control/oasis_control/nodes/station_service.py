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


if TYPE_CHECKING:
    from oasis_control.input.station_input import StationInput
    from oasis_control.lego_models.station_manager import StationManager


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
        self.optical: Optical = Optical()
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
                msg: Row = json.loads(self.camera.recv(4096))
            except BlockingIOError:
                break
            if msg["kind"] != "shared":
                continue
            self.receipts.append(msg)
            now: int = time.time_ns()
            ns: int = msg["source"]
            mm, clear, _ = msg["value"]
            valid: bool = clear is False and ns <= msg["receipt"] <= msg["done"] <= now
            self.view = self.optical.observe(
                ns, mm / 1000 if valid and mm is not None else None, now
            )
            rows.append(self.view)
        return rows

    def status(self) -> Row:
        m: StationManager = self.manager
        s: StationInput = self.station
        now: float = time.time()
        r = m.join.latest if m.join else None
        feed = m.feeder_sample
        return {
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
            "pending": False,
        }

    def tick(self) -> None:
        self.manager.poll_measurements()
        self.manager.measurements(self.views())
        if (
            not self.observer.is_alive()
            and time.monotonic() > self.restart
            and not self.station.leased
        ):
            self.observer.join()
            self.observer = self.start_camera()
            self.restart = time.monotonic() + 10
        try:
            data, address = self.commands.recvfrom(16384)
        except BlockingIOError:
            return
        try:
            if json.loads(data).get("action") != "status":
                raise ValueError("Unknown command")
            self.commands.sendto(
                json.dumps(self.status(), allow_nan=False).encode(), address
            )
        except (OSError, ValueError, AttributeError, TypeError):
            return

    def close(self) -> None:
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
