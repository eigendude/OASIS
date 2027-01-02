# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Serial, non-authorizing native intake. No updates to video or control state."""

from __future__ import annotations

import socket
import time
from collections.abc import Callable
from dataclasses import dataclass

from oasis_control.nodes.station_direct import WIRE
from oasis_control.nodes.station_direct import observation
from oasis_control.train import contact
from oasis_control.train import stripe
from oasis_control.train.optical_wire import Origin
from oasis_control.train.optical_wire import Packet
from oasis_control.train.optical_wire import Stamp
from oasis_control.train.optical_wire import State

Peer = tuple[int, int, int]


@dataclass(frozen=True)
class Binding:
    """Pinned before launch, never learned from a received datagram."""

    origin: Origin
    peer: Peer  # SCM_CREDENTIALS pid, uid, gid
    generation: int
    survey: str
    counters: tuple[int, int, int]
    age_ns: int
    gap_ns: int
    clock_error_ns: int
    camera_pid: int | None = None
    stride: int | None = None
    witness_lock: str | None = None


@dataclass(frozen=True)
class Result:
    """Journal the input datagram alongside this assessment, including on rejection."""

    stamp: Stamp | None
    state: State | None
    reason: int | None
    issue: str
    diagnostic_t0_m: float | None = None


def check(ok: bool, issue: str) -> None:
    if not ok:
        raise ValueError(issue)


def provisional(p: Packet, b: Binding) -> None:
    """Check identities in the producer's held evidence without promoting it."""
    t = p.stamp
    d = p.evidence["detail"]
    check(
        type(d) is dict
        and d["camera_pid"] == b.camera_pid
        and type(b.camera_pid) is int
        and b.camera_pid > 0
        and d["stride"] == b.stride
        and type(b.stride) is int
        and b.stride >= 640
        and b.stride % 2 == 0,
        "mode",
    )
    check(
        all(
            type(d[k]) is int and d[k] == getattr(t, k)
            for k in (
                "generation",
                "ordinal",
                "sequence",
                "sensor_ns",
                "header_ns",
                "exposure_us",
                "dropped",
                "failed",
            )
        ),
        "plane stamp",
    )
    check(
        all(type(d[k]) is int for k in ("complete_ns", "available_ns", "ready_ns"))
        and t.sensor_ns
        <= d["complete_ns"]
        <= d["available_ns"]
        <= d["ready_ns"]
        <= t.start_mono_ns,
        "plane clocks",
    )
    check(
        d["registration"] == p.origin.registration.hex()
        and d["intrinsics"] == p.origin.calibration.hex()
        and bool(b.witness_lock)
        and d["witness"]["lock"] == b.witness_lock,
        "plane witness",
    )
    a = d["candidate"]
    fit = a["fit"]
    c = fit["contact"]
    check(
        fit["ns"] == c["ns"] == t.header_ns
        and c["registration"] == c["shared_parameter_key"] == d["registration"]
        and fit["track_survey"] == c["survey"] == b.survey
        and c["camera_calibration"] == stripe.BINNED
        and c["camera_frame"] == "camera",
        "held provenance",
    )
    check(
        all(d[k] == v for k, v in c["native"].items())
        and set(c["native"]) == set(d) - {"candidate", "status", "camera_pid"},
        "held metadata",
    )
    if a["clear"] is True:
        check(
            not d["witness"]["occupied"]
            and not c.get("candidates")
            and c["s_m"] is None
            and a["exit_px"] is None
            and c["status"] == "missing",
            "held clear conflict",
        )


def evidence(p: Packet, b: Binding) -> float | None:
    t = p.stamp
    e = p.evidence
    fit = e["fit"]
    if p.state == State.PROVISIONAL:
        # The envelope carries only the rejection. Candidate coordinates,
        # clearance and phase evidence stay in detail until reviewed.
        check(
            e.get("exit_px") is None
            and not any(
                e.get(k) is not None
                for k in ("s_m", "rear_m", "legacy_rear_m", "departure", "return")
            )
            and fit
            == {
                "kind": "station",
                "quality": "missing",
                "ns": t.header_ns,
                "track_survey": b.survey,
            },
            "provisional leakage",
        )

    check(
        type(fit) is dict
        and fit["kind"] == "station"
        and type(fit["ns"]) is int
        and fit["ns"] == t.header_ns,
        "fit",
    )
    check(
        e["survey"] == b.survey == fit["track_survey"]
        and e["crop"] == [8, 8, 3280, 2460]
        and e["format"] == "I420 BT.601 full",
        "geometry",
    )
    check(type(e["producer_pid"]) is int and e["producer_pid"] == b.peer[0], "pid")
    check(
        not {"gid", "publisher", "decoded_ns", "pipeline_valid"}.intersection(
            e.keys() | fit.keys()
        ),
        "foreign provenance",
    )
    for stage in ("departure", "return"):
        if stage in e:
            check(
                type(e[stage]) is dict and e[stage]["ns"] == t.header_ns, "phase stamp"
            )
    exit_px = e.get("exit_px")
    check(exit_px is None or (type(exit_px) is int and 0 <= exit_px < 640), "exit")
    check(
        fit.get("rear_m") is None and not fit.get("registration_valid"),
        "independent rear required",
    )
    sample = fit.get("contact", {})
    check(type(sample) is dict, "contact")
    if (
        b.camera_pid is not None
        or p.state == State.PROVISIONAL
        and isinstance(e.get("detail"), dict)
    ):
        check(
            p.state == State.PROVISIONAL
            or p.state
            in (
                State.REJECTED,
                State.AMBIGUOUS,
                State.MISSING,
                State.CONFLICT,
                State.WITHDRAWN,
            ),
            "unreviewed producer",
        )
        provisional(p, b)
    raw = None
    if p.observer:
        r = WIRE.unpack(p.observer)
        check(
            (r[1], r[2], r[3], r[4], r[8], r[24], r[25], r[31])
            == (
                t.generation,
                t.sequence,
                t.sensor_ns,
                t.header_ns,
                t.exposure_us,
                t.dropped,
                t.failed,
                t.ordinal,
            ),
            "v1 identity",
        )
        check(
            t.start_mono_ns <= r[46] <= r[47] <= t.done_mono_ns
            and r[48] <= t.done_wall_ns
            and not any((r[51], r[52], *r[54:]))
            and r[53] == 1,
            "v1 continuity",
        )
        raw = observation(p.observer, t.header_ns)
    if p.state in (State.DIRECT, State.CLEAR):
        check(p.reason == 0, "positive reason")
    if p.state == State.CLEAR:
        check(
            e["clear"] is True
            and exit_px is None
            and raw is None
            and not p.observer
            and not sample.get("candidates")
            and sample.get("status", "missing") == "missing"
            and all(
                obj.get(k) is None
                for obj in (e, fit, sample)
                for k in ("s_m", "legacy_rear_m", "legacy_exit_px", "exit_px")
            )
            and not any(
                obj.get("ambiguous") or obj.get("occupied") for obj in (e, fit, sample)
            )
            and e["clear_evidence"]["ns"] == t.header_ns,
            "clear conflict",
        )
        return None
    if p.state not in (State.DIRECT, State.OCCUPIED):
        check(e["clear"] is None and p.reason != 0, "negative evidence")
        return None
    check(e["clear"] is False, "occupied")
    if p.state == State.OCCUPIED:
        check(
            not sample.get("supported") and sample.get("s_m") is None,
            "unsupported position",
        )
        return None
    check(
        not any(
            obj.get("ambiguous")
            or obj.get("conflict")
            or obj.get("provisional")
            or obj.get("withdrawn")
            for obj in (e, fit, sample)
        ),
        "conflicting position",
    )
    x = sample["s_m"]
    check(
        type(x) in (float, int)
        and contact.SPAN[0] <= x <= contact.SPAN[1]
        and type(sample["ns"]) is int
        and sample["ns"] == t.header_ns
        and sample["status"] == "observed"
        and sample["supported"] is True
        and sample["grid"]["aligned"] is True,
        "direct",
    )
    check(
        sample["camera_frame"] == "camera"
        and sample["camera_calibration"] == stripe.BINNED
        and b.origin.calibration.hex() == contact.SPEC["intrinsics"]
        and sample["survey"] == b.survey == contact.SPEC["survey"]
        and sample["registration"]
        == sample["shared_parameter_key"]
        == b.origin.registration.hex()
        == contact.DIGEST,
        "registration",
    )
    check(
        raw is not None
        and all(
            sample[k] == raw[k]
            for k in ("native", "grid", "candidates", "status", "s_m")
        ),
        "v1 conflict",
    )
    return float(x)


class Intake:
    """One receiver lifetime. Fatal continuity errors require a fresh binding."""

    def __init__(self, binding: Binding):
        binding.origin.check()
        check(
            0 < binding.age_ns
            and 0 < binding.gap_ns
            and 0 <= binding.clock_error_ns < binding.age_ns
            and binding.peer[0] > 0,
            "invalid limits",
        )
        self.binding = binding
        self.last: Stamp | None = None
        self.current: Result | None = None
        self.fault = ""
        self.remaining = 16

    def begin_turn(self) -> None:
        self.remaining = 16

    def withdraw(self, why: str) -> Result:
        self.fault = self.fault or why or "withdrawn"
        self.current = None
        return Result(None, None, None, self.fault)

    def check_time(self, t: Stamp, wall: int, mono: int) -> None:
        b = self.binding
        check(
            0 < t.header_ns <= t.done_wall_ns <= wall < t.header_ns + b.age_ns
            and 0
            < t.sensor_ns
            <= t.start_mono_ns
            <= t.done_mono_ns
            <= mono
            < t.sensor_ns + b.age_ns
            and t.exposure_us > 0,
            "age",
        )
        offset = wall - mono
        check(
            max(
                abs(offset - (t.header_ns - t.sensor_ns)),
                abs(offset - (t.done_wall_ns - t.done_mono_ns)),
            )
            <= b.clock_error_ns,
            "clocks",
        )

    def reconcile(self, result: Result, stamp: Stamp) -> bool:
        """Compare with independent per-exposure evidence, including both clocks.

        A match never restores, promotes or refreshes an observation. A delayed
        contradiction invalidates subsequent observations on this channel too.
        """
        if self.fault or result.stamp is None:
            return False
        if result.stamp != stamp:
            self.withdraw("independent stamp conflict")
            return False
        return True

    def read(self, wall: int, mono: int) -> Result | None:
        if self.current and self.current.stamp:
            try:
                self.check_time(self.current.stamp, wall, mono)
            except ValueError as exc:
                self.withdraw(str(exc))
        return self.current

    def poll(
        self,
        channel: socket.socket,
        receive: Callable[[socket.socket, int, int, int], bytes | None],
    ) -> tuple[bytes, Result] | None:
        """Use the launcher's nonblocking credential-checking transport, once."""
        if self.fault or not self.remaining:
            return None
        try:
            data = receive(channel, *self.binding.peer)
        except (EOFError, OSError, ValueError) as exc:
            return b"", self.withdraw(type(exc).__name__)
        if data is None:
            return None
        return data, self.receive(
            data, self.binding.peer, time.time_ns(), time.monotonic_ns()
        )

    def receive(self, data: bytes, peer: Peer, wall: int, mono: int) -> Result:
        """Called by the existing serialized executor, after ancillary verification."""
        if self.fault:
            return self.withdraw(self.fault)
        if not data:
            return self.withdraw("disconnect")
        if not self.remaining:
            return self.withdraw("overflow")
        self.remaining -= 1
        b = self.binding
        if peer != b.peer or peer[0] <= 0:
            return self.withdraw("credentials")
        try:
            p = Packet.decode(data)
        except (ValueError, RecursionError, OverflowError):
            return self.withdraw("framing")
        t = p.stamp
        try:
            check(
                p.origin == b.origin
                and t.generation == b.generation > 0
                and t.ordinal > 0,
                "origin",
            )
            self.check_time(t, wall, mono)
            check((t.dropped, t.failed, t.queue_lost) == b.counters, "loss")
            a = self.last
            if a:
                check(
                    (
                        t.delivery,
                        t.ordinal,
                        t.sequence,
                        t.previous_sensor_ns,
                        t.previous_header_ns,
                    )
                    == (
                        a.delivery + 1,
                        a.ordinal + 1,
                        a.sequence + 1,
                        a.sensor_ns,
                        a.header_ns,
                    ),
                    "sequence",
                )
                check(
                    0 < t.sensor_ns - a.sensor_ns <= b.gap_ns
                    and 0 < t.header_ns - a.header_ns <= b.gap_ns
                    and t.done_mono_ns > a.done_mono_ns
                    and t.done_wall_ns > a.done_wall_ns,
                    "gap",
                )
            else:
                check(
                    t.delivery == 1
                    and (t.previous_sensor_ns, t.previous_header_ns) == (0, 0),
                    "first",
                )
            x = evidence(p, b)
        except (
            KeyError,
            ValueError,
            TypeError,
            IndexError,
            RecursionError,
            OverflowError,
        ) as exc:
            issue = str(exc) if isinstance(exc, ValueError) else "payload"
            self.withdraw(issue)
            return Result(t, p.state, p.reason, issue)
        self.last = t
        self.current = None
        if p.state in (State.CONFLICT, State.WITHDRAWN):
            self.withdraw(p.state.name)
        if p.state != State.DIRECT:
            return Result(t, p.state, p.reason, p.state.name)
        self.current = Result(t, p.state, p.reason, "shadow", x)
        return self.current
