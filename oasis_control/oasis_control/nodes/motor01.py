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
import gc
import json
import os
import socket
import time
from dataclasses import asdict
from dataclasses import replace
from math import ceil
from math import isfinite
from multiprocessing import get_context
from multiprocessing.process import BaseProcess
from pathlib import Path
from threading import Thread
from typing import TYPE_CHECKING
from typing import Any

from oasis_control.nodes.train_shadow import observe
from oasis_control.nodes.train_shadow import passive_inputs
from oasis_control.nodes.train_shadow import record
from oasis_control.nodes.train_shadow import send
from oasis_control.train.commission import BLOCK
from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.commission import WINDOW
from oasis_control.train.commission import Run
from oasis_control.train.commission import configure
from oasis_control.train.commission import pin_count
from oasis_control.train.control import DISPATCH
from oasis_control.train.control import SETTLE
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Measurements
from oasis_control.train.control import Motion
from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import LAG
from oasis_control.train.estimate import Dynamics
from oasis_control.train.estimate import Response
from oasis_control.train.estimate import Timeline
from oasis_control.train.motor import MotorAdapter
from oasis_control.train.objective import Objective
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import EXTENDED
from oasis_control.train.qualification import Reservation
from oasis_control.train.qualification import qualify
from oasis_control.train.track import travel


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
        self.pins: socket.socket | None = None
        path: Path = root / "pins.sock"
        if os.environ.get("OASIS_PIN_DIAGNOSTICS") == "1":
            self.pins = listener(path)
        elif path.is_socket():
            # The previous owner always created this socket
            path.unlink()
        images: socket.socket
        writer: socket.socket
        self.camera: socket.socket
        self.log: socket.socket
        self.camera, images = socket.socketpair(type=socket.SOCK_DGRAM)
        self.camera.setblocking(False)
        self.log, writer = socket.socketpair(type=socket.SOCK_DGRAM)
        self.log.setblocking(False)
        self.root: Path = root
        self.images: socket.socket = images
        self.writer: socket.socket = writer
        self.trace: Path = root / f"run-{time.time_ns()}.jsonl"
        self.workers: list[BaseProcess] = [self.worker(0), self.worker(1)]
        self.repair: Thread | None = None
        self.retry_at: float = 0
        self.lost: int = 0
        self.pin_quality: str = "missing" if self.pins else "disabled"
        self.offset: float = time.monotonic() - time.time()
        self.run: Run | None = None
        self.unused: Reservation | None = None
        self.manual: Timeline | None = None
        self.until: float = 0
        self.session: int = 0
        self.audio: bool = False
        self.level: Sample[float] | None = None
        self.audio_error: str = ""
        self.first_audio: float | None = None
        self.tail: Measurements | None = None
        self.since: float = 0
        self.last: float = 0
        self.pending: bytes | None = None
        self.pin_time: float = 0
        self.count: int | None = None
        self.pose: float = 0
        self.rear: float | None = None
        self.cost: float = 0
        self.seq: int = 0
        self.begin_cpu: float = 0
        self.stopped: float = -float("inf")
        self.state: dict[str, Any] = {"phase": "idle", "pwm": 0}
        self.fault: str = ""
        self.meters: tuple[tuple[int, int, int, int, float, float, bool, int], ...] = ()
        self.poll: float = 0

    def worker(self, index: int) -> BaseProcess:
        if index == 0:
            child: BaseProcess = get_context("spawn").Process(
                target=observe,
                args=(self.images, self.root / "cal", float("inf"), False, "shared"),
                daemon=True,
            )
        else:
            child = get_context("spawn").Process(
                target=record,
                args=(self.writer, self.trace, float("inf"), True),
                daemon=True,
            )
        child.start()
        return child

    def restore(self, index: int) -> None:
        # Keep spawn and filesystem work off the command timer. The parent
        # retains the other socket ends, so no live channel changes hands
        if index == 1:
            self.trace = self.root / f"run-{time.time_ns()}.jsonl"
        self.workers[index] = self.worker(index)

    def supervise(self, now: float) -> None:
        if self.repair and self.repair.is_alive():
            return
        for index, worker in enumerate(self.workers):
            if worker.is_alive():
                continue
            if index == 0:
                self.pose = 0
                self.rear = None
            elif self.run or now < self.stopped + EXTENDED + WATCHDOG:
                self.lost = max(1, self.lost)
            if now >= self.retry_at:
                # Bound retries even when the disk stays full
                self.retry_at = now + 3
                self.repair = Thread(target=self.restore, args=(index,), daemon=True)
                self.repair.start()
                return

    def write_trace(self, row: dict[str, Any]) -> None:
        if "inputs" in row:
            row["meters"] = self.meters
            row["poll"] = self.poll
            row["gc_counts"] = gc.get_count()
            row["timer_cpu"] = time.thread_time() - self.begin_cpu
        row["session"] = self.session
        row["trace_incomplete"] = bool(self.lost)
        try:
            if send(self.log, row):
                return
        except (ValueError, TypeError):
            pass
        self.lost += 1

    def start_trace(self, msg: dict[str, Any], now: float, seconds: float) -> None:
        self.session = time.time_ns()
        self.lost = 0
        self.since = self.last = now
        self.level = None
        self.first_audio = None
        self.audio_error = ""
        self.audio = msg.get("audio") is True or msg["action"] == "accelerate"
        self.write_trace(
            {
                "start": now,
                "request": msg.get("sent"),
                "admitted": time.monotonic(),
                "operation": msg["action"],
                "supervised": msg.get("supervised") is True,
                "amount": msg.get("amount"),
                "through": msg.get("through", False),
                "pwm": msg.get("pwm"),
                "motor": msg.get("motor", "01"),
                "profile": msg.get("profile"),
                "plane_mm": STATION_PLANE.position,
                "offset": self.offset,
                "wall_ns": time.time_ns(),
            }
        )
        if self.audio:
            self.write_trace(
                {
                    "audio_start": self.session,
                    "seconds": ceil(seconds + EXTENDED + WATCHDOG + 1),
                }
            )

    def close(self) -> None:
        if self.run:
            self.finish("conductor shutdown")
        if self.repair:
            self.repair.join()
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
        if self.pins:
            self.pins.close()
        for sock in (
            self.commands,
            self.camera,
            self.log,
            self.images,
            self.writer,
        ):
            sock.close()
        os.close(self.lock)

    def finish(self, reason: str) -> None:
        self.station.end_study()
        if self.run and isinstance(self.run.control, Controller):
            self.tail = self.run.control.measurements
        self.run = None
        self.unused = None
        self.state.update(phase="stopped", reason=reason, pwm=0)
        stamp: float = time.monotonic()
        self.stopped = stamp
        if self.tail:
            self.tail.history.add(stamp, 0)
        self.write_trace(dict(self.state, stop=stamp))

    def read_pins(self, now: float) -> None:
        # Optional diagnostics have their own clock. Never lend an ADC
        # timestamp to a pin block or substitute a request for missing data
        if self.pins is None:
            return
        if self.pin_time and now - self.pin_time + WINDOW >= WATCHDOG:
            self.count = None
            self.pin_quality = "stale"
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
                self.pin_quality = "pin timestamp"
                continue
            self.pin_time = stamp
            motion: Motion | None = self.run.motion if self.run else None
            transition: bool = bool(
                motion
                and motion.previous != motion.pwm
                and stamp <= motion.changed + WATCHDOG + WINDOW
            )
            block: bytes = raw[8:]
            try:
                self.count = pin_count(block)
            except ValueError as error:
                self.pin_quality = str(error)
                if self.pin_quality == "direction or invalid pin level":
                    self.fault = self.pin_quality
                elif block.count(2) == BLOCK:
                    self.fault = "unexpected high output"
                elif transition and len(block) == BLOCK:
                    self.pin_quality = "transition"
                continue
            self.pin_quality = "stable"
            if motion is None and self.count and not self.manager.motor_duty_cycle:
                self.fault = "unexpected applied count"
            if motion and self.count != motion.pwm:
                if transition and self.count == motion.previous:
                    self.pin_quality = "transition"
                else:
                    self.fault = "unexpected applied count"

    def feedback(self, now: float) -> Inputs:
        rows: list[dict[str, Any]] = []
        for _ in range(BATCH):
            try:
                rows.append(json.loads(self.camera.recv(4096)))
            except BlockingIOError:
                break
        i: Inputs = passive_inputs(now, round((now - self.offset) * 1e9), rows)
        if i.views:
            view: Sample[View] = i.views[0]
            if (
                view.done is not None
                and 0 <= view.source <= view.received <= view.done <= now
            ):
                self.pose = view.source
                self.rear = (
                    view.value.rear
                    if view.value.rear is not None
                    and isfinite(view.value.rear)
                    and view.value.clear is False
                    else None
                )
        self.read_pins(now)
        # The callback group cannot interleave with this snapshot
        self.meters = tuple(self.manager.meters)
        self.manager.meters.clear()
        if any(len(q) == q.maxlen for q in (self.manager.pairs, self.manager.scans)):
            self.fault = "electrical backlog"
        pairs = tuple(
            Sample(t + self.offset, done, done, value)
            for t, done, value in self.manager.pairs
        )
        scans = tuple(
            Sample(t + self.offset, done, done, value)
            for t, done, value in self.manager.scans
        )
        self.manager.pairs.clear()
        self.manager.scans.clear()
        taps: tuple[float, float] | None = self.manager.traction_sample
        meters: tuple[float, Feed] | None = self.manager.feeder_sample
        rail: Sample[Rail] | None = None
        feed: Sample[Feed] | None = None
        if taps:
            source: float = taps[0] + self.offset
            if 0 <= now - source < WATCHDOG:
                rail = Sample(source, now, now, Rail(None, taps[1]))
        if meters and 0 <= now - (meters[0] + self.offset) < WATCHDOG:
            feed = Sample(meters[0] + self.offset, now, now, meters[1])
        if self.manager.traction_alarm:
            self.fault = "driver or feeder alarm"
        if abs(time.monotonic() - time.time() - self.offset) > DISPATCH:
            self.fault = "clock change"
        self.supervise(now)
        if self.audio:
            for _ in range(BATCH):
                try:
                    msg = json.loads(self.log.recv(4096))
                except BlockingIOError:
                    break
                if "error" in msg:
                    self.audio_error = msg["error"]
                    continue
                stamp: float = msg["stamp"] / 1e9 + self.offset
                if self.since <= stamp <= msg["done"] <= now:
                    if self.first_audio is None:
                        self.first_audio = stamp
                    self.level = Sample(stamp, msg["done"], now, msg["level"])
        return replace(
            i,
            feed=feed,
            rail=rail,
            feeds=pairs,
            rails=scans,
            audio=(
                self.level
                if self.level and now - self.level.source < WATCHDOG
                else None
            ),
            endpoint=self.manager.single_writer,
            stop=self.fault,
        )

    def step(self, i: Inputs) -> None:
        active: Run | None = self.run
        if active is None:
            if self.manual:
                self.manual.update(
                    Response(i.now, 0, None, i.rail.value.volts if i.rail else None),
                    i.history + i.views,
                    Dynamics({}, 0, 0, 0, 0),
                )
                self.state.update(
                    rear=self.manual.pose.x, velocity=self.manual.pose.velocity
                )
                if i.now >= self.until:
                    self.manual = None
                    self.state.update(phase="observed")
                    self.stopped = i.now
            # Keep braking, rail decay and delayed exposures after the stop.
            # Never retain command authority for observation
            if self.manual or i.now < self.stopped + EXTENDED + WATCHDOG:
                if (
                    not self.manual
                    and not self.manager.motor_duty_cycle
                    and i.rail
                    and i.rail.source >= self.stopped + SETTLE + WATCHDOG
                    and not i.rail.value.matches(0)
                ):
                    self.state["stop_fault"] = "unexpected output"
                if self.tail and self.tail.passages.start >= 0:
                    self.tail.observe(i, 0, self.tail.passages.start)
                    study = self.tail.study
                    if study.laps and study.scored != self.state.get("scored"):
                        self.state.update(
                            scored=study.scored, lap=asdict(study.laps[-1])
                        )
                self.seq += 1
                self.write_trace(
                    {
                        "seq": self.seq,
                        "phase": "manual" if self.manual else "after stop",
                        "wall_ns": time.time_ns(),
                        "clock": time.monotonic(),
                        "estop": self.station.estop,
                        "pins": self.count,
                        "pin_quality": self.pin_quality,
                        "scored": self.state.get("scored"),
                        "lap": self.state.get("lap"),
                        "inputs": asdict(i),
                        "duty": self.manager.motor_duty_cycle,
                        "pin_end": self.pin_time,
                    },
                )
            elif self.audio:
                self.write_trace({"audio_end": self.session})
                self.audio = False
            return
        if not self.station.studying:
            self.finish("E-stop" if self.station.estop else "manual takeover")
            return
        now: float = i.now
        control: Controller | Objective = active.control
        # Charge gaps at the configured ceiling. Reserve the full watchdog
        # tail for a stopped process. RMS exposure is a proxy, not joules
        limit: float = active.motion.limits.max_amps
        peak: float = max(i.feed.value.station, i.feed.value.far) if i.feed else limit
        for pair in i.feeds:
            peak = max(peak, pair.value.station, pair.value.far)
        # A new reading cannot fill a preceding gap in acquisition
        if (
            not i.feed
            or now - self.last >= WATCHDOG
            or i.feed.source - self.last >= WATCHDOG
        ):
            peak = limit
        # The persistent reservation also covers acquisition and owner
        # loss. The live proxy begins with dispatch and covers decay
        if active.motion.started:
            self.cost += max(0, now - max(self.last, active.motion.started)) * peak**2
        self.last = now
        if (
            now - self.since + active.reserve >= active.seconds
            or self.cost + limit**2 * active.reserve >= active.amp2_seconds
        ):
            i = replace(i, stop="time or current exposure")
        if (
            not i.stop
            and not active.motion.pwm
            and active.motion.phase in ("acquire", "recover")
            and not active.fits(now - self.since, self.cost)
        ):
            i = replace(i, stop="insufficient resources to complete objective")
        ready: bool = True
        if (
            self.audio
            and not active.motion.started
            and isinstance(control, Objective)
            and control.mode in ("accelerate", "check")
        ):
            ready = bool(
                i.audio
                and self.first_audio is not None
                and i.audio.source - self.first_audio >= 0.5
                and not self.audio_error
                and not self.lost
            )
            if not ready and (self.audio_error or now - self.since > 3):
                i = replace(i, stop=i.stop or "missing audio pre-trigger")
        i = replace(i, authority=True, clear=ready)
        requested: int = (
            control.study.target.pwm
            if isinstance(control, Controller)
            else active.motion.limits.start
        )
        d: Decision = self.station.step_study(i)
        if d.pwm:
            self.unused = None
        dispatched: float = time.monotonic()
        cpu: float = time.thread_time() - self.begin_cpu
        self.seq += 1
        self.state = {
            "phase": d.phase,
            "reason": d.reason,
            "requested": requested,
            "proposed": d.proposed,
            "pwm": d.pwm,
            "sent_at": d.sent_at,
            "launch": active.motion.started or None,
            "movement": active.motion.departed,
            "approach_start": active.motion.approach_start,
            "measured_zero": active.motion.zero,
            "rear": active.motion.pose.x,
            "still": active.motion.pose.still(),
            "elapsed": now - self.since,
            "max_feeder_a2_s": self.cost,
            "reserved_a2_s": active.amp2_seconds,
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
        else:
            self.state.update(
                circuits=control.circuits,
                origin=control.origin,
                return_plane=(
                    control.detector.plane.position if control.detector else None
                ),
                nominal_travel_mm=(
                    travel(control.circuits, control.origin, control.motion.pose.x)
                    if (
                        control.mode == "lap"
                        and d.phase == "parked"
                        and control.origin is not None
                        and control.motion.pose.x is not None
                    )
                    else None
                ),
                last_crossing=control.last_edge,
                zero_since=control.motion.zero,
                braking_mm=control.motion.coast,
            )
        self.write_trace(
            dict(
                self.state,
                duty=self.manager.motor_duty_cycle,
                estimate=(
                    asdict(active.motion.timeline.estimate)
                    if active.motion.timeline.estimate
                    else None
                ),
                inputs=asdict(i),
                crossing=d.crossing,
                dispatched=dispatched,
                wall_ns=time.time_ns(),
                pin_end=self.pin_time,
                pins=self.count,
                pin_quality=self.pin_quality,
                response_since=active.motion.response_since,
                settled=active.motion.steady,
                baseline=active.motion.response.step.baseline,
                taps=self.manager.traction_sample,
                through_cpu=cpu,
                dispatch=dispatched - now,
            ),
        )
        if not self.station.studying:
            if isinstance(control, Controller):
                self.tail = control.measurements
            self.run = None
            self.stopped = dispatched
            # Only a normal terminal decision without a positive write.
            # Exceptions, owner loss and takeover never pass this path
            if self.unused:
                self.unused.cancel_unused()
                self.unused = None

    def dispatch(self, msg: dict[str, Any], i: Inputs) -> list[str] | None:
        action: str = msg["action"]
        if action == "status":
            return None
        if action == "stop":
            if self.run:
                self.finish("local stop")
            if self.manual:
                self.manual = None
                self.stopped = i.now
                self.state.update(phase="observation stopped")
            return None
        preview: bool = action == "preview"
        mode: str = msg["mode"] if preview else action
        if action == "observe":
            seconds: float = msg["amount"]
            if not 0 < seconds <= 3600 or self.run or self.manual or self.audio:
                raise ValueError("need idle recorder and duration in (0,3600]")
            self.tail = None
            self.manual = Timeline()
            self.until = i.now + seconds
            self.state = {"phase": "observing"}
            self.start_trace(msg, i.now, seconds)
            return None
        issues: list[str] = []
        if msg.get("clear") is not True or not 0 <= i.now - msg["sent"] < WATCHDOG:
            issues.append("request lacks current route, motor and exposure clearance")
        supervised: bool = msg.get("supervised") is True
        if supervised and not msg.get("amount"):
            issues.append("need explicit supervised check duration")
        if self.run or self.station.studying or self.manual or self.audio:
            issues.append("already running")
        try:
            self.station.require_neutral()
        except RuntimeError as error:
            issues.append(str(error))
        if i.stop:
            issues.append(i.stop)
        if not i.endpoint:
            issues.append("need sole connected writer")
        if not i.feed or i.feed.value.alarm:
            issues.append("need fresh paired feeders without alarm")
        if not i.rail or not i.rail.value.matches(0) or self.manager.motor_duty_cycle:
            issues.append("need fresh zero rail and idle demand")
        if self.count:
            issues.append("unexpected applied count")
        if self.rear is None or not self.pose or not 0 <= i.now - self.pose < LAG:
            issues.append("need recent visible rear")
        active: Run | None = None
        debit: Reservation | None = None
        motor: str = msg.get("motor", "01")
        profile: dict[str, Any] = msg.get("profile", {})
        if not self.run and not self.manager.motor_duty_cycle:
            try:
                profile, debit = qualify(
                    self.root,
                    motor,
                    profile,
                    i.now,
                    i.now - self.offset,
                    operation=mode,
                    supervised=supervised,
                )
            except (
                OSError,
                ValueError,
                KeyError,
                AttributeError,
                TypeError,
                OverflowError,
            ) as exc:
                issues.append(f"protection unavailable ({exc})")
        try:
            active = configure(
                profile,
                mode == "check",
                mode=mode,
                amount=msg.get("amount", 0),
                pwm=msg.get("pwm"),
                motor=msg.get("motor", "01"),
                through=msg.get("through") is True,
            )
            if (
                mode == "lap"
                and isinstance(active.control, Objective)
                and self.rear is not None
            ):
                active.control.plan(self.rear)
            # The adapter constructor validates the bin map without writing
            MotorAdapter(self.manager, active.control, active.counts)
        except (KeyError, ValueError, TypeError, OverflowError, AttributeError) as exc:
            issues.append(f"{mode} request profile incomplete or invalid ({exc})")
        if (
            active
            and i.feed
            and not all(
                0 <= current <= active.motion.limits.max_amps
                for current in (i.feed.value.station, i.feed.value.far)
            )
        ):
            issues.append("idle current outside load limits")
        if preview:
            return issues
        if issues or not active or not debit:
            raise ValueError(", ".join(issues) or "need idle protection check")
        try:
            debit.save()
            expired: bool = time.monotonic() - msg["sent"] >= WATCHDOG
            if expired:
                debit.cancel_unused()
        except (OSError, ValueError) as exc:
            raise ValueError("cannot reconcile motor exposure") from exc
        if expired:
            raise ValueError("expired before ownership, reservation cancelled")
        msg["profile"] = profile
        self.station.begin_study(active.control, active.counts)
        self.tail = None
        self.run = active
        self.unused = debit
        self.cost = 0
        self.state = {"phase": "acquire"}
        self.start_trace(msg, i.now, active.seconds)
        return None

    def tick(self) -> None:
        try:
            address: str | None = None
            data: bytes | None = None
            error: str = ""
            issues: list[str] | None = None
            try:
                data, address = self.commands.recvfrom(16384)
            except BlockingIOError:
                pass
            # Sample after receipt. A request arriving during feedback
            # belongs to the next decision and must pass the same age gate
            self.begin_cpu = time.thread_time()
            self.poll = time.monotonic()
            self.manager.poll_rail()
            self.manager.poll_meters()
            now: float = time.monotonic()
            self.fault = ""
            i: Inputs = self.feedback(now)
            if data is not None:
                try:
                    issues = self.dispatch(json.loads(data), i)
                except (
                    AttributeError,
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
                    admission_issues=issues,
                    endpoint=i.endpoint,
                    duty=self.manager.motor_duty_cycle,
                    pins=(
                        self.count if now - self.pin_time + WINDOW < WATCHDOG else None
                    ),
                    pin_quality=self.pin_quality,
                    trace_incomplete=bool(self.lost),
                    observer=self.workers[0].is_alive(),
                    recorder=self.workers[1].is_alive(),
                    volts=i.rail.value.volts if i.rail else None,
                    feed=asdict(i.feed.value) if i.feed else None,
                    estop=self.station.estop,
                    camera_age=now - self.pose if self.pose else None,
                    rear_mm=self.rear if now - self.pose < LAG else None,
                    feed_age=now - (pair[0] + self.offset) if pair else None,
                    adc_age=now - (taps[0] + self.offset) if taps else None,
                    fault=i.stop,
                    trace=str(self.trace),
                    session=self.session,
                    audio=str(self.root / str(self.session)) if self.audio else None,
                    audio_error=self.audio_error,
                    audio_rms=i.audio.value if i.audio else None,
                )
                try:
                    self.commands.sendto(json.dumps(reply).encode(), address)
                except OSError:
                    pass
        except Exception:
            self.finish("input or writer exception")
            raise
