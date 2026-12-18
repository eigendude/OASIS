################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station-local dispatch in the conductor's existing serialized callback."""

from __future__ import annotations

import fcntl
import json
import os
import socket
import time
from dataclasses import asdict
from dataclasses import replace
from multiprocessing import get_context
from multiprocessing.process import BaseProcess
from pathlib import Path
from typing import TYPE_CHECKING
from typing import Any

from oasis_control.nodes.train_shadow import observe
from oasis_control.nodes.train_shadow import passive_inputs
from oasis_control.nodes.train_shadow import record
from oasis_control.nodes.train_shadow import send
from oasis_control.train.commission import BLOCK
from oasis_control.train.commission import RESERVE
from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.commission import WINDOW
from oasis_control.train.commission import Run
from oasis_control.train.commission import configure
from oasis_control.train.commission import pin_count
from oasis_control.train.control import DISPATCH
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Motion
from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import LAG
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample


if TYPE_CHECKING:
    from oasis_control.input.station_input import StationInput
    from oasis_control.lego_models.station_manager import StationManager


def listener(path: Path) -> socket.socket:
    path.unlink(missing_ok=True)
    sock: socket.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.bind(str(path))
    sock.setblocking(False)
    return sock


class StationRun:
    """No ROS command subscriber, spare writer, saved demand or automatic restart."""

    def __init__(
        self, station: StationInput, manager: StationManager, root: Path
    ) -> None:
        if root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
            raise PermissionError("Need a private Station directory")
        self.lock: int = os.open(root, os.O_RDONLY)
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.station: StationInput = station
        self.manager: StationManager = manager
        self.commands: socket.socket = listener(root / "control.sock")
        self.pins: socket.socket = listener(root / "pins.sock")
        images: socket.socket
        writer: socket.socket
        self.camera: socket.socket
        self.log: socket.socket
        self.camera, images = socket.socketpair(type=socket.SOCK_DGRAM)
        self.camera.setblocking(False)
        self.log, writer = socket.socketpair(type=socket.SOCK_DGRAM)
        self.log.setblocking(False)
        self.trace: Path = root / f"run-{time.time_ns()}.jsonl"
        self.workers: list[BaseProcess] = [
            get_context("spawn").Process(
                target=observe,
                args=(images, root / "cal", float("inf"), False, "shared"),
                daemon=True,
            ),
            get_context("spawn").Process(
                target=record,
                args=(writer, self.trace, float("inf"), True),
                daemon=True,
            ),
        ]
        for worker in self.workers:
            worker.start()
        images.close()
        writer.close()
        self.offset: float = time.monotonic() - time.time()
        self.run: Run | None = None
        self.since: float = 0
        self.last: float = 0
        self.pending: bytes | None = None
        self.pin_time: float = 0
        self.count: int | None = None
        self.pose: float = 0
        self.cost: float = 0
        self.seq: int = 0
        self.begin_cpu: float = 0
        self.after_stop: float = 0
        self.state: dict[str, Any] = {"phase": "idle", "pwm": 0}
        self.fault: str = ""

    def close(self) -> None:
        if self.run:
            self.finish("conductor shutdown")
        for channel in (self.log, self.camera):
            try:
                channel.send(b"", socket.MSG_DONTWAIT)
            except OSError:
                pass
        for worker in self.workers:
            worker.join(timeout=2)
            if worker.is_alive():
                worker.terminate()
                worker.join(timeout=1)
        for sock in (self.commands, self.pins, self.camera, self.log):
            sock.close()
        os.close(self.lock)

    def finish(self, reason: str) -> None:
        self.station.end_study()
        self.run = None
        self.state.update(phase="stopped", reason=reason, pwm=0)
        stamp: float = time.monotonic()
        self.after_stop = stamp + LAG + 2
        send(self.log, dict(self.state, stop=stamp))

    def read_pins(self, now: float) -> None:
        # A bad window is never replaced with the last requested PWM
        for _ in range(4):
            raw: bytes
            if self.pending is not None:
                raw, self.pending = self.pending, None
            else:
                try:
                    raw = self.pins.recv(BLOCK + 9)
                except BlockingIOError:
                    break
            stamp: float = int.from_bytes(raw[:8], "little") / 1e9
            # A capture completed during feedback belongs to the next
            # decision. Keep the original timestamp and full expiry check
            if now < stamp <= time.monotonic():
                self.pending = raw
                break
            self.count = None
            if (
                not self.pin_time < stamp <= time.monotonic()
                or not 0 <= now - stamp + WINDOW < WATCHDOG
            ):
                self.fault = "pin timestamp"
                continue
            self.pin_time = stamp
            try:
                self.count = pin_count(raw[8:])
            except ValueError as error:
                self.fault = str(error)

    def feedback(self, now: float) -> Inputs:
        rows: list[dict[str, Any]] = []
        for _ in range(BATCH):
            try:
                rows.append(json.loads(self.camera.recv(4096)))
            except BlockingIOError:
                break
        i: Inputs = passive_inputs(now, round((now - self.offset) * 1e9), rows)
        if i.views:
            self.pose = max(self.pose, i.views[0].source)
        self.read_pins(now)
        taps: tuple[float, float] | None = self.manager.traction_sample
        meters: tuple[float, Feed] | None = self.manager.feeder_sample
        rail: Sample[Rail] | None = None
        feed: Sample[Feed] | None = None
        if taps and self.count is not None:
            source: float = min(self.pin_time - WINDOW, taps[0] + self.offset)
            if 0 <= now - source < WATCHDOG:
                rail = Sample(source, now, now, Rail(self.count, taps[1]))
        if meters and 0 <= now - (meters[0] + self.offset) < WATCHDOG:
            feed = Sample(meters[0] + self.offset, now, now, meters[1])
        if self.manager.traction_alarm:
            self.fault = "driver or feeder alarm"
        if abs(time.monotonic() - time.time() - self.offset) > DISPATCH:
            self.fault = "clock change"
        if not all(w.is_alive() for w in self.workers):
            # The outer tick drops study ownership before propagating.
            # Restart the service inactive with a fresh pair of workers
            raise RuntimeError("observation or recording worker failed")
        return replace(
            i,
            feed=feed,
            rail=rail,
            endpoint=self.manager.single_writer,
            stop=self.fault,
        )

    def step(self, i: Inputs) -> None:
        active: Run | None = self.run
        if active is None:
            # Keep braking, rail decay and delayed exposures after the stop.
            # Never retain command authority for observation
            if i.now < self.after_stop:
                self.seq += 1
                if not send(
                    self.log,
                    {
                        "seq": self.seq,
                        "phase": "after stop",
                        "inputs": asdict(i),
                        "duty": self.manager.motor_duty_cycle,
                        "pin_end": self.pin_time,
                    },
                ):
                    self.state["trace_incomplete"] = True
            return
        if not self.station.studying:
            self.finish("E-stop" if self.station.estop else "manual takeover")
            return
        now: float = i.now
        control: Controller | Motion = active.control
        # Charge gaps at the configured ceiling. Reserve the full watchdog
        # tail for a stopped process. RMS exposure is a proxy, not joules
        limit: float = active.motion.limits.max_amps
        peak: float = max(i.feed.value.station, i.feed.value.far) if i.feed else limit
        self.cost += (now - self.last) * peak**2
        self.last = now
        if (
            now - self.since + RESERVE >= active.seconds
            or self.cost + limit**2 * RESERVE >= active.amp2_seconds
        ):
            i = replace(i, stop="time or current exposure")
        if self.count is None or now - self.pin_time + WINDOW >= WATCHDOG:
            i = replace(i, stop=i.stop or "lost pin feedback")
        i = replace(i, authority=True, clear=True)
        if self.count and self.count not in active.counts:
            i = replace(i, stop="unexpected applied count")
        d: Decision = self.station.step_study(i)
        dispatched: float = time.monotonic()
        cpu: float = time.thread_time() - self.begin_cpu
        self.seq += 1
        self.state = {
            "phase": d.phase,
            "reason": d.reason,
            "pwm": d.pwm,
            "elapsed": now - self.since,
            "max_feeder_a2_s": self.cost,
            "seq": self.seq,
            "plane_mm": STATION_PLANE.position,
        }
        if isinstance(control, Controller):
            self.state.update(
                stage=control.study.stage,
                scored=control.study.scored,
                exclusions=dict(control.study.exclusions),
                needed=control.progress.needed,
                since=control.progress.since,
                nominal_mm=control.progress.nominal_mm,
                rejected=dict(control.passages.rejected),
                reliable=control.passages.reliable,
                lap=asdict(control.study.laps[-1]) if control.study.laps else None,
            )
        if not send(
            self.log,
            dict(
                self.state,
                inputs=asdict(i),
                crossing=d.crossing,
                dispatched=dispatched,
                wall_ns=time.time_ns(),
                pin_end=self.pin_time,
                taps=self.manager.traction_sample,
                through_cpu=cpu,
                dispatch=dispatched - now,
            ),
        ):
            self.finish("recording lost")
        if not self.station.studying:
            self.run = None
            self.after_stop = dispatched + LAG + 2

    def dispatch(self, msg: dict[str, Any], i: Inputs) -> None:
        action: str = msg["action"]
        if action == "status":
            return
        if action == "stop":
            if self.run:
                self.finish("local stop")
            return
        if (
            action not in ("check", "study")
            or msg.get("clear") is not True
            or not 0 <= i.now - msg["sent"] < WATCHDOG
        ):
            raise ValueError("need a fresh local clearance")
        if self.run or self.station.studying:
            raise ValueError("already running")
        if (
            i.stop
            or not i.endpoint
            or not i.feed
            or i.feed.value.alarm
            or not i.rail
            or i.rail.value.count != 0
            or not abs(i.rail.value.volts) <= 0.05
            or not self.pose
            or not 0 <= i.now - self.pose < LAG
        ):
            raise ValueError(
                i.stop or "need fresh zero, feeders, camera and sole endpoint"
            )
        active: Run = configure(msg["profile"], action == "check")
        self.station.begin_study(active.control, active.counts)
        self.run = active
        self.cost = 0
        self.since = self.last = i.now
        self.state = {"phase": "acquire"}
        if not send(
            self.log,
            {
                "start": i.now,
                "profile": msg["profile"],
                "plane_mm": STATION_PLANE.position,
            },
        ):
            self.finish("recording unavailable")
            raise ValueError("recording unavailable")

    def tick(self) -> None:
        try:
            address: str | None = None
            data: bytes | None = None
            error: str = ""
            try:
                data, address = self.commands.recvfrom(16384)
            except BlockingIOError:
                pass
            # Sample after receipt. A request arriving during feedback
            # belongs to the next decision and must pass the same age gate
            now: float = time.monotonic()
            self.begin_cpu = time.thread_time()
            self.fault = ""
            i: Inputs = self.feedback(now)
            if data is not None:
                try:
                    self.dispatch(json.loads(data), i)
                except (
                    ValueError,
                    TypeError,
                    KeyError,
                    OverflowError,
                    RuntimeError,
                ) as exc:
                    error = str(exc)
            self.step(i)
            if address:
                taps = self.manager.traction_sample
                pair = self.manager.feeder_sample
                reply: dict[str, Any] = dict(
                    self.state,
                    error=error,
                    endpoint=i.endpoint,
                    duty=self.manager.motor_duty_cycle,
                    pins=(
                        self.count if now - self.pin_time + WINDOW < WATCHDOG else None
                    ),
                    # A fresh differential ADC reading is useful even
                    # without the independent pin sampler. Keep these
                    # distinct. Admission still requires both
                    volts=(
                        taps[1]
                        if taps and 0 <= now - (taps[0] + self.offset) < WATCHDOG
                        else None
                    ),
                    feed=asdict(i.feed.value) if i.feed else None,
                    estop=self.station.estop,
                    camera_age=now - self.pose if self.pose else None,
                    feed_age=now - (pair[0] + self.offset) if pair else None,
                    adc_age=now - (taps[0] + self.offset) if taps else None,
                    fault=i.stop,
                    trace=str(self.trace),
                )
                try:
                    self.commands.sendto(json.dumps(reply).encode(), address)
                except OSError:
                    pass
        except Exception:
            self.finish("input or writer exception")
            raise
