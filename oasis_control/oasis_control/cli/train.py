################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Inspect Station or attend one installed, immutable forward operation."""

from __future__ import annotations

import argparse
import json
import math
import os
import select
import shutil
import signal
import socket
import sys
import tempfile
import time
from collections import deque
from collections.abc import Callable
from pathlib import Path

from oasis_control.cli.station_electrical import capture
from oasis_control.cli.station_electrical import send
from oasis_control.measurement.support import Row
from oasis_control.train import booking
from oasis_control.train import contact
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train import feasibility
from oasis_control.train import home
from oasis_control.train import production
from oasis_control.train import stripe
from oasis_control.train.experiment import DISPATCH
from oasis_control.train.experiment import LEASE
from oasis_control.train.experiment import ZERO
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import check_branch
from oasis_control.train.failures import Cleanup
from oasis_control.train.observations import ADMISSION_NS
from oasis_control.train.observations import admission_age
from oasis_control.train.observations import retain
from oasis_control.train.operation import Operation
from oasis_control.train.operation import Point
from oasis_control.train.operation import check_files
from oasis_control.train.operation import rest
from oasis_control.train.operation import window
from oasis_control.train.vision import live
from oasis_control.train.vision import supported


class Attendance:
    """Consume the foreground SSH stream on the decision thread. No reconnect."""

    def __init__(self, fd: int) -> None:
        self.fd: int = fd
        self.buffer: bytes = b""
        # Match the sender's bounded tail by stamp. Keep Station monotonic
        # seconds separate from both hosts' Unix nanoseconds.
        self.receipts: deque[tuple[int, float, int]] = deque(maxlen=32)
        self.checked: float = 0
        self.stamp: int = 0
        self.received: float = 0
        self.start: float = time.monotonic()

    def wait(self, reply: socket.socket) -> None:
        """Consume genuine pulses while the one owner request is outstanding."""
        # Bound the whole reply wait even when the console keeps writing
        deadline: float = time.monotonic() + 1
        while True:
            now: float = time.monotonic()
            if now >= deadline:
                raise TimeoutError("Owner reply timeout")
            remaining: float = min(deadline, self.received + 0.2) - now
            readers: list[int | socket.socket] = [self.fd, reply]
            ready, _, _ = select.select(readers, [], [], max(0, remaining))
            if self.fd in ready or reply not in ready:
                self.check()
            if reply in ready:
                return

    def check(self) -> None:
        # Match the attended console's 200 ms gap and 50 ms skew allowance.
        # Check the last pulse even when the producer stalls with stdin open.
        now: float = time.monotonic()
        self.checked = now
        if self.received and not 0 <= now - self.received < 0.2:
            raise RuntimeError("Attendance gap")
        for _ in range(8):
            if not select.select([self.fd], [], [], 0)[0]:
                break
            part: bytes = os.read(self.fd, 1024)
            if not part:
                raise RuntimeError("Attendance ended")
            self.buffer += part
            if len(self.buffer) > 2048:
                raise RuntimeError("Invalid pulse stream")
            while b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                value: int = int(line)
                wall: int = time.time_ns()
                if value <= self.stamp or not -50_000_000 < wall - value < 200_000_000:
                    raise RuntimeError("Stale attendance")
                self.stamp = value
                self.received = now
                self.receipts.append((value, now, wall))
        if (
            not self.stamp
            or now - self.received >= 0.2
            or not -50_000_000 < time.time_ns() - self.stamp < 200_000_000
        ):
            raise RuntimeError("Missing attendance")


def select_route(action: str, count: int, pwm: int | None) -> str:
    if action == "laps":
        return f"laps-{count}" if pwm is None else f"laps-{count}-{pwm}"
    if action == "observe" and count != 1:
        return f"observe-{count}"
    return "lap" if pwm is None else f"lap-{pwm}"


def lookup(root: Path, key: str) -> str:
    if os.path.lexists(root / "operation.pending"):
        raise RuntimeError("Review previous operation and archive before another start")
    if key.startswith("drive-"):
        request: Row = cruise.itinerary(root, key)
        cruise.check_drive(root, request)
        return cruise.digest(request)
    index: Path = Path(os.environ["OASIS_TRAIN_ROUTES"])
    if index.is_symlink() or index.stat().st_mode & 0o222:
        raise ValueError("Expected read-only route manifest")
    digest: str = json.loads(index.read_bytes()).get(key, "")
    if not digest:
        raise ValueError(f"No reviewed route for {key}")
    return digest


def survey(root: Path) -> Row:
    """Collect one passive rest window off the owner and outside any lease."""
    query: Row = {"action": "status", "pulse_preview": True}
    s: Row = send(root, query)
    if (
        s.get("phase") == "idle"
        and not s.get("manual_owner")
        and not s.get("autonomous")
        and not s.get("estop")
        and s.get("view", {}).get("rear_m") is None
    ):
        # The direct graph runs at 1 Hz. Require 850 ms of exposures
        # independently, leaving room for receipt and the final snapshot.
        time.sleep(1.35)
        s = send(root, query)
    return s


def prepare(root: Path, key: str, *, resident: bool = False) -> Row:
    return _preview(root, key, lookup(root, key), resident)


def pin_sources(state: Row, audit: Row) -> None:
    """Pin samples to existing writers. Counts and live progress still apply."""
    if state.get("operation_version") != 3:
        raise RuntimeError("Station IRMS contract mismatch")
    data: Row = state["source_evidence"]
    if data.get("stripe_limit_ns", ADMISSION_NS) != ADMISSION_NS:
        raise RuntimeError("Station admission limit mismatch")
    readers: list[Row] = [data["electrical"][str(i)] for i in range(6)]
    publication: Row = data["publication"]
    if (
        any(r["count"] != 1 for r in readers)
        or publication["count"] != 1
        or data["info"]["counts"] != [1, 1]
        or any(v[1] != 1 for v in data["before"]["counts"].values())
    ):
        raise RuntimeError("Publisher count changed during preflight")
    identities: list[str] = [
        r.get("gid", "") for r in (*readers, publication, data["info"], data["image"])
    ]
    if len(set(identities)) != 9 or any(
        len(g) != 32 or g == "0" * 32 for g in identities
    ):
        raise RuntimeError("Missing or ambiguous admission publisher identity")
    if audit.setdefault("writers", identities) != identities:
        raise RuntimeError("Admission publisher changed")
    if any(not 0 <= r["age_ns"] < LEASE * 1e9 for r in readers):
        raise RuntimeError("Stale electrical reader during admission")


def preflight(
    root: Path, initial: Row, check: Callable[[], None], audit: Row, stops: Row
) -> None:
    """Observe only. Never book, challenge, repeat a preview or wait past a stop."""
    idle(initial, None, time.time_ns())
    start: float = time.monotonic()
    first: Row = {}
    state: Row = initial
    audit.update(start_mono=start, samples=[])
    while time.monotonic() - start < 3:
        check()
        state = send(root, {"action": "status", "pulse_preview": True})
        now: float = time.monotonic()
        wall: int = time.time_ns()
        sample: Row = state["source_evidence"]
        audit["samples"].append(sample)
        idle(state, None, wall)
        if (
            not state["supervisor"]
            or state.get("child") is not False
            or any(
                state[k] != initial[k]
                for k in ("supervisor", "generation", "firmware_direction")
            )
            or state.get("resident_available") is not True
        ):
            raise RuntimeError("Preflight superseded or control unavailable")
        pin_sources(state, audit)
        proof: Evidence = Evidence(stops)
        if state["firmware_direction"] == "reverse":
            proof.direction = -1
        elif state["firmware_direction"] != "forward":
            raise RuntimeError("Unknown unpowered direction")
        for index, reading in sample["checks"]:
            check_branch(index, reading, stops)
        proof.check(sample["latest"], wall)
        proof.fresh(wall)
        if not proof.zero_ns:
            raise RuntimeError("Missing measured zero during preflight")
        if not 0 <= now - start < 3:
            break
        if (
            state["sources_ready"] is not True
            or not live(state, wall)
            or not 0 < sample["period_s"] < DISPATCH
            or not admission_age(state["view"].get("ns"), wall)
        ):
            first = {}
            continue
        if not first:
            first = sample
        elif (
            sample["image"]["source"] - first["image"]["source"] >= 500_000_000
            and sample["info"]["source"] > first["info"]["source"]
            and sample["qualified_mono"] > first["qualified_mono"]
            and all(
                r["source"] > first["electrical"][key]["source"]
                for key, r in sample["electrical"].items()
            )
        ):
            audit["end_mono"] = now
            return
    raise TimeoutError(
        "No consistent fresh idle source window within 3 s" + source_failure(state)
    )


def source_failure(state: Row) -> str:
    """Explain a refused sample using only its own readiness evidence."""
    if state.get("sources_ready") is True:
        return ""
    if state.get("electrical_ready") is False:
        reason: str = (
            state.get("electrical_issue") or "Electrical readiness unavailable"
        )
    elif state.get("electrical_ready") is True and state.get("sources_ready") is False:
        reason = "CameraInfo progress unavailable or expired"
    else:
        reason = "Source readiness unknown"
    return (
        f" · {reason}, info_progress_ns={state.get('camera_info_progress_ns')}, "
        f"adc_age_s={state.get('adc_age')}, feed_age_s={state.get('feed_age')}"
    )


def _preview(
    root: Path,
    key: str,
    digest: str,
    resident: bool,
    *,
    audit: Row | None = None,
    stage: str = "prepared",
) -> Row:
    preview: Row = {"action": "preview", "digest": digest}
    if key.startswith("drive-"):
        preview["drive"] = key
    if resident:
        preview["resident_preview"] = True
        if stage != "final" and (
            key.startswith(("drive-j1-", "drive-station-")) or cruise.fixed(key)
        ):
            preview["next_frame"] = True
    s: Row = send(root, preview)
    if audit is not None:
        audit[stage] = s["source_evidence"]
        audit[stage]["client_receipt_ns"] = time.time_ns()
        pin_sources(s, audit)
    if resident and (not s.get("resident_available") or not s.get("stop_path")):
        raise RuntimeError("Resident worker or stop channel unavailable")
    if "plan" not in s:
        raise RuntimeError("Owner busy or preview superseded")
    plan: Row = s["plan"]
    r: Row = plan["request"]
    if (
        s.get("operation_version") != 3
        or plan["digest"] != digest
        or r["operation"] != key
        or plan["issues"]
        or s.get("sources_ready") is not True
        or not live(s, time.time_ns())
        or not supported(s["view"]["ns"], time.time_ns(), r["policy"])
        or (not r.get("drive") and s["view"].get("rear_m") is None)
    ):
        raise RuntimeError(
            f"Unavailable owner, route or origin {plan['issues']}, "
            f"version={s.get('operation_version')}, "
            f"digest_match={plan['digest'] == digest}, key={r['operation']}, "
            f"sources={s.get('sources_ready')}, observer={s['observer']}, "
            f"camera_age={s['camera_age']}, rear_m={s['view'].get('rear_m')}"
            f"{source_failure(s)}"
        )
    if r.get("drive"):
        departure_view(s["view"], r["policy"])
    else:
        number(s["view"]["rear_m"])
    if "visits" in r:
        check_program(s, r)
    check_files(root, r)
    Operation(r)
    if "pulse_ms" in r.get("drive", {}) and "contact" in s["view"]:
        feasibility.require(feasibility.evaluate(s, r["drive"], time.time_ns()))
    if audit is not None:
        audit[stage]["client_validation_ns"] = time.time_ns()
    return s


def check_program(state: Row, route: Row) -> None:
    lo, hi = route["policy"]["origin_mm"]
    entry: Row = route["drive"].get("entry", {})
    if entry:
        departure.origin(state, time.time_ns(), entry["origin_mm"])
    elif not lo <= number(state["view"].get("rear_m")) * 1000 <= hi:
        raise ValueError("Program requires a visible departure in the origin window")
    if len(json.dumps(state["plan"])) + len(route["operation"]) > 15360:
        # Leave 1 KiB in the owner datagram for the bounded launch fields
        raise ValueError("Program exceeds owner packet capacity")


def departure_view(view: Row, policy: Row) -> str:
    """Describe the current observation. Reassess at the resident zero hold."""
    view = stripe.Stream(policy).read(view, time.time_ns())
    clear: object = view.get("clear")
    if type(clear) is not bool or (clear and view.get("rear_m") is not None):
        raise ValueError("Invalid departure observation")
    if view.get("rear_m") is None:
        return "clear" if clear else "occupied"
    position: float = number(view["rear_m"]) * 1000
    return (
        "exit"
        if "origin_mm" in policy and position < policy["origin_mm"][0]
        else "visible"
    )


def number(value: object) -> float:
    """Reject booleans, nulls and nonfinite or coerced readings."""
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError("Invalid measurement")
    return float(value)


def idle(s: Row, session: int | None, now: int) -> None:
    """A new launch and a completed park both require a clear latch."""
    if s["estop"] is True:
        raise RuntimeError("Station E-stop latched")
    if s["estop"] is not False or (session is not None and s["reason"] != "completed"):
        raise RuntimeError("Cannot verify idle withdrawal")
    withdrawn(s, session, now)


def withdrawn(s: Row, session: int | None, now: int) -> None:
    """Prove withdrawal without treating a protected stop as launch ready."""
    taps: list[float] = s["tap_v"]
    if (
        s["phase"] != "idle"
        or (
            s["estop"] is not False
            and not (
                session is not None
                and s["estop"] is True
                and s.get("protected") is True
            )
        )
        or any(s[k] is not False for k in ("pending", "autonomous", "cruise", "park"))
        or s["manual_owner"] != ""
        or s["fault"] != ""
        or s["ff"] != [0, 0]
        or number(s["duty"]) != 0
        or number(s["programmed"]) != 0
        or s["endpoint"] is not True
        or abs(number(s["volts"])) > ZERO
        or not isinstance(taps, list)
        or len(taps) != 2
        or any(not 0 <= number(v) <= ZERO for v in taps)
        or any(not 0 <= number(s[k]) < LEASE for k in ("adc_age", "feed_age"))
        or s["feed"]["alarm"] is not False
        or (
            session is not None
            and (
                type(s["session"]) is not int
                or s["session"] != session
                or type(s["zero_ns"]) is not int
                or type(s["stop_ns"]) is not int
                or not 0 < s["stop_ns"] < s["zero_ns"] <= now
            )
        )
    ):
        raise RuntimeError("Cannot verify idle withdrawal")


def verify(
    root: Path,
    policy: Row,
    session: int | None = None,
    *,
    evidence: Row | None = None,
    registration: str | None = None,
    previous: stripe.Stream | None = None,
) -> float:
    """Require independent fresh parked evidence. Never search under power."""
    stream: stripe.Stream = stripe.Stream(policy)
    if previous is not None:
        if stream.enabled != previous.enabled:
            raise RuntimeError("Changed stripe policy at rest")
        stream = previous
    if stream.enabled and (
        registration is not None or "station_installation" in policy
    ):
        raise RuntimeError("Conflicting rest registration")
    limits: list[float] = policy["park_mm"]
    if registration is not None:
        if (
            registration != contact.DIGEST
            or policy.get("contact_registration") != registration
            or "station_installation" in policy
        ):
            raise RuntimeError("Unpaired T0 rest")
        limits = [x * 1000 for x in contact.SPAN]
    samples: deque[Point] = window(policy)
    proof: deque[Row] = deque(maxlen=samples.maxlen)
    zero: int | None = None
    before: tuple[int, Row] | None = None
    end: float = time.monotonic() + 2
    while time.monotonic() < end:
        s: Row = send(root, {"action": "status"})
        now: int = time.time_ns()
        row: Row | None = None
        try:
            idle(s, session, now)
            v: Row = s["view"]
            stamp: int = v["ns"]
            if (
                not live(s, now)
                or type(stamp) is not int
                or not 0 < stamp <= now
                or (session is not None and stamp <= s["stop_ns"])
            ):
                raise RuntimeError("No fresh direct rear at rest")
            if stream.enabled:
                if (
                    not 0 < s["zero_ns"] < stamp
                    or (zero is not None and zero != s["zero_ns"])
                    or now - stamp > policy["gap_s"] * 1e9
                ):
                    raise ValueError("Stale or pre-zero stripe")
                zero = s["zero_ns"]
                # A repeated status poll is harmless only for the identical
                # post-zero exposure. Never advance the camera twice
                if samples and samples[-1][0] == stamp:
                    v = stripe.Stream(policy).read(v, now)
                else:
                    v = stream.read(v, now)
                row = {
                    "stripe": v["stripe"],
                    "contact": v["contact"],
                    "receipt_ns": v["receipt_ns"],
                }
            if "station_installation" in policy:
                if (
                    policy["station_installation"] != home.installation()
                    or stamp <= s["zero_ns"]
                    or (zero is not None and zero != s["zero_ns"])
                ):
                    raise ValueError("Changed installation or pre-zero rest")
                local_edge, radius = home.stripe(v, now)
                zero = s["zero_ns"]
                row = home.observation(v, now, local_edge, radius)
                if not home.registration().inside(local_edge, radius):
                    raise ValueError("Unresolved Station endpoint")
            if registration is not None:
                if zero is not None and zero != s["zero_ns"]:
                    raise ValueError("Changed zero during T0 rest")
                if now - stamp > policy["gap_s"] * 1e9:
                    raise ValueError("Stale T0 rest contact")
                row = v["contact"]
                zero = s["zero_ns"]
                # The final firmware scan can precede delivery of the first
                # post-zero image. Validate the current image, but never
                # count a frame exposed at or before zero as rest.
                if stamp <= s["zero_ns"]:
                    contact.position(v)
                    if samples or (
                        before is not None
                        and (
                            stamp < before[0]
                            or (stamp == before[0] and row != before[1])
                        )
                    ):
                        raise ValueError("Reordered or conflicting T0 exposure")
                    before = stamp, row
                    continue
            point: Point = (
                stamp,
                (
                    contact.position(v)
                    if registration is not None
                    else 1000 * number(v["rear_m"])
                ),
            )
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            raise RuntimeError("Invalid rest evidence") from exc
        if samples and stamp <= samples[-1][0]:
            if point != samples[-1] or (
                row is not None
                and (
                    proof[-1] != row
                    if registration is not None or stream.enabled
                    else home.conflicting(proof[-1], row)
                )
            ):
                raise RuntimeError("Reordered or conflicting rear")
            continue
        if samples and stamp - samples[-1][0] > policy["gap_s"] * 1e9:
            samples.clear()
            proof.clear()
        if row is not None:
            proof.append(row)
        samples.append(point)
        retain(samples, policy)
        position: float | None = rest(list(samples), policy)
        if (
            position is not None
            and supported(stamp, now, policy)
            and limits[0] <= position <= limits[1]
            and time.monotonic() < end
        ):
            if evidence is not None and proof:
                evidence.update(
                    zero_ns=zero, rest_exposures=list(proof)[-len(samples) :]
                )
            return position
    raise RuntimeError("No verified park. Use manual Start under supervision")


def check_archive(folder: Path) -> None:
    # Require closure and sequence integrity independently of physical rest
    log: str = (folder / "reader.log").read_text()
    streams: list[list[str]] = [
        line.split() for line in log.splitlines() if " gaps " in line
    ]
    if (
        {r[0] for r in streams}
        != {
            "analog",
            "camera",
            "direct0.v3",
            "direct1.v3",
            "info",
            "joint.v3",
            "power0.v3",
            "power1.v3",
            "rail",
            "state",
            "uncertainty",
        }
        or any(int(r[1]) <= 0 or int(r[3]) or int(r[5]) for r in streams)
        or " dropped 0 failed 0" not in log
    ):
        raise RuntimeError("Incomplete native recording")
    audio: Path = folder / "microphone"
    meta: Row = json.loads((audio / "audio.json").read_bytes())
    frames: int = 0
    blocks: int = 0
    last: int = 0
    with (audio / "audio.jsonl").open() as src:
        for line in src:
            row: Row = json.loads(line)
            if row["first"] != frames or row["stamp_ns"] <= last or row["frames"] <= 0:
                raise RuntimeError("Interrupted microphone")
            last = row["stamp_ns"]
            frames += row["frames"]
            blocks += 1
    if (
        not frames
        or meta.get("error")
        or meta.get("overrun")
        or (meta["rate"], meta["channels"], meta["format"]) != (48000, 1, "S16_LE")
        or meta["blocks"] != blocks
        or meta["frames"] != frames
        or meta["closed_ns"] < last
        or (audio / "audio.pcm").stat().st_size != 2 * frames
    ):
        raise RuntimeError("Incomplete microphone archive")


def operate(
    root: Path,
    msg: Row,
    drive: Operation,
    pulse: Attendance | None,
    local: Callable[[], None] | None = None,
) -> None:
    """Exchange one decision per reply. No recorder or background renewal."""
    sid: int = msg["session"]
    if (pulse is None) != (local is not None) or ("resident" in msg) != (pulse is None):
        raise ValueError("Explicit operation mode required")
    complete: bool = False
    attempted: bool = False
    received: Row = {}
    request: Row = {**msg, "mode": "event"}
    end: float = time.monotonic() + msg["plan"]["seconds"] + 10
    try:
        while True:
            if pulse is not None:
                pulse.check()
                if not drive.start and time.monotonic() - pulse.start > 3:
                    raise TimeoutError("Authorization expired before entry")
                request["attendance"] = pulse.received
            elif local is not None and (attempted or "launch_deadline" not in request):
                local()
            attempted = True
            received = send(root, request, pulse.wait if pulse else None)
            if received.get("session") != sid:
                raise RuntimeError("Wrong session")
            if not received["pending"]:
                complete = True
                if (
                    "drive" in msg
                    and received.get("reason")
                    in ("operator cancellation", "cruise expired")
                    and not received.get("journal_error")
                    and not received.get("protected")
                    and not received.get("withdrawal_error")
                    and not received.get("estop")
                ):
                    withdrawn(received, sid, time.time_ns())
                    drive.stopped = received["reason"]
                    return
                if (
                    received.get("reason") != "completed"
                    or not received.get("zero_ns")
                    or received.get("journal_error")
                ):
                    reason: str = received.get("reason") or "Withdrawal unverified"
                    raise RuntimeError(f"Operation or withdrawal failed: {reason}")
                if drive.local is True:
                    withdrawn(received, sid, time.time_ns())
                    if (
                        not received.get("motion")
                        or not received.get("polarity_ns")
                        or received.get("rest_mm") is None
                        or received.get("diagnostic_loss")
                    ):
                        raise RuntimeError("Incomplete local evidence")
                    drive.local_registration = (received.get("feasibility") or {}).get(
                        "registration"
                    )
                    drive.local_rest = number(received["rest_mm"])
                    drive.terminal = True
                    drive.index = len(drive.legs)
                if drive.coasting is True:
                    withdrawn(received, sid, time.time_ns())
                    drive.stopped = (
                        "speed goal coast"
                        if drive.drive.get("speed_m_s")
                        else "programmed coast"
                    )
                return
            if time.monotonic() >= end:
                raise TimeoutError("Operation timeout")
            if received["phase"] == "withdrawal":
                request = {"action": "status", "session": sid}
                continue
            if received["phase"] != "run":
                raise RuntimeError("Unexpected owner phase")
            start: float = time.monotonic()
            wall: int = time.time_ns()
            decision: Row = drive.step(received, wall, time.monotonic_ns())
            if local:
                if "delivery" in received:
                    decision["delivery"] = received["delivery"]
                if drive.fixed and drive.waiting and "requested" not in decision:
                    decision["waiting"] = drive.waiting
                decision["leg"] = (
                    drive.legs[drive.index]["kind"]
                    if drive.index < len(drive.legs)
                    else "withdrawal"
                )
            if drive.regulator:
                decision["complete_ns"] = time.time_ns()
                decision["complete_mono_ns"] = time.monotonic_ns()
            if "regulation" in decision:
                decision["regulation"]["compute_ns"] = (
                    time.monotonic_ns() - decision["decision_mono_ns"]
                )
            if time.monotonic() - start >= DISPATCH:
                raise TimeoutError("Late decision")
            request = {
                **decision,
                "action": "renew",
                "session": sid,
                "decision_ns": wall,
            }
    finally:
        cleanup: Cleanup = Cleanup()
        evidence: Row = {"last": received, "session": sid}
        if attempted and not complete:
            with cleanup.attempt("withdrawal"):
                evidence["stop"] = send(
                    root, {"action": "stop", "failed": True, "session": sid}
                )
            with cleanup.attempt("withdrawal evidence"):
                time.sleep(1.2)
                after: Row = send(root, {"action": "status"})
                evidence["after"] = after
                if (
                    after.get("session") != sid
                    or after.get("pending")
                    or not after.get("zero_ns")
                ):
                    raise RuntimeError("Withdrawal unverified")
                withdrawn(after, sid, time.time_ns())
                if after["estop"] is True:
                    evidence["verified_protective_withdrawal"] = True
        if cleanup.original is not None:
            with cleanup.attempt("failure evidence"):
                evidence.update(
                    attendance_receipts=list(pulse.receipts) if pulse else None,
                    attendance_checked=pulse.checked if pulse else None,
                    failure=repr(cleanup.original),
                    cleanup=[[k, repr(v)] for k, v in cleanup.errors],
                )
                (root / str(sid) / "failure.json").write_text(
                    json.dumps(evidence, allow_nan=False)
                )
        cleanup.finish()


def check_reserved_drive(
    root: Path,
    original: Row,
    reservation: Row,
    accepted: float,
    *,
    audit: Row | None = None,
) -> float:
    """Recheck the exact accepted request after durable storage, before run."""
    # No durable writes or directory creation after the fresh challenge
    if not 0 <= time.monotonic() - accepted < 1:
        raise TimeoutError("Reservation commit expired")
    pending: Path = root / "operation.pending"
    if pending.is_symlink() or json.loads(pending.read_bytes()) != reservation:
        raise ValueError("Changed drive reservation")
    cruise.guard(root, reservation["resident"])
    start: float = time.monotonic()
    key: str = original["plan"]["request"]["operation"]
    current: Row = _preview(
        root, key, reservation["digest"], True, audit=audit, stage="final"
    )
    idle(current, None, time.time_ns())
    path: Row = current["stop_path"]
    previous: Row = original["stop_path"]
    if (
        any(current[k] != original[k] for k in ("generation", "supervisor", "plan"))
        or any(
            path[k] != previous[k]
            for k in ("address", "input_gid", "scan_gid", "connections")
        )
        or path["source_ns"] < previous["source_ns"]
        or path["session"] != 0
    ):
        raise RuntimeError("Drive admission superseded during reservation")
    deadline: float = min(accepted + 1, start + DISPATCH, number(path["deadline"]))
    if not start <= time.monotonic() < deadline:
        raise TimeoutError("Expired drive admission")
    now_ns: int = time.time_ns()
    if (
        "pulse_ms" in current["plan"]["request"].get("drive", {})
        and "contact" in current["view"]
    ):
        if not admission_age(current["view"].get("ns"), now_ns):
            raise ValueError("Expired Station T0 observation before dispatch")
    if audit is not None:
        audit["final"]["dispatch_eligible_ns"] = now_ns
        audit["final"]["dispatch_deadline_mono"] = deadline
    # A preview and run are serviced on separate 50 ms ticks. Bound the
    # run independently, without extending authority or the original B path.
    return min(accepted + 1, time.monotonic() + DISPATCH, number(path["deadline"]))


def execute(
    root: Path,
    s: Row,
    rich: bool,
    *,
    resident: Row | None = None,
    commit: Callable[[Row], None] | None = None,
    audit: Row | None = None,
    local: Callable[[], None] | None = None,
) -> Row:
    if (
        (resident is None) != (local is None)
        or (resident is None) != (commit is None)
        or (rich and resident is not None)
    ):
        raise ValueError("Invalid execution mode")
    plan: Row = s["plan"]
    request: Row = plan["request"]
    drive: Operation = Operation(request)
    if drive.regulator or drive.positioner:
        from ament_index_python.packages import get_package_share_directory

        controller = drive.regulator or drive.positioner
        assert controller
        controller.prepare(
            Path(get_package_share_directory("oasis_perception_py"))
            / "config/track.npz"
        )
    if rich:
        from oasis_drivers.launch.fastdds import configure
        from oasis_drivers.ros.discovery import use_local_discovery

        os.environ["OASIS_SKIP_NETWORK_READY_CHECK"] = "1"
        configure()
        # Every mandatory native recording topic originates on Station.
        # Avoid discovering remote video and HUD graphs during admission.
        use_local_discovery()
        reader: Path = Path(os.environ["OASIS_STATION_READER"])
        if not os.access(reader, os.X_OK):
            raise RuntimeError("Missing native reader")
    # Only a native recording spools data into shared memory. A drive
    # must still commit its actual control records before authorization.
    ram: Path = Path("/dev/shm")
    if rich:
        if min(shutil.disk_usage(folder).free for folder in (root, ram)) < 2 * 1024**3:
            raise RuntimeError("Insufficient recording space")
        memory: str = Path("/proc/meminfo").read_text().split("MemAvailable:")[1]
        if int(memory.split()[0]) < 2 * 1024**2:
            raise RuntimeError("Insufficient available memory")
    msg: Row = {
        "action": "run",
        "digest": plan["digest"],
        "plan": plan,
        "generation": s["generation"],
        "supervisor": s["supervisor"],
        "clear": plan["topology"],
        "pre_roll_s": 10 if rich else 0,
    }
    if "drive" in request:
        if resident is None:
            raise ValueError("Resident operation required")
        cruise.check_drive(root, request)
        cruise.guard(root, resident["resident"])
        msg["drive"] = request["operation"]
    pulse: Attendance | None = None
    if resident is None:
        msg["foreground"] = True
        for sig in (signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.default_int_handler)
        if rich:
            os.environ["OASIS_CAPTURE_DIR"] = tempfile.mkdtemp(prefix="train.", dir=ram)
        pulse = Attendance(sys.stdin.fileno())
        print("READY", flush=True)
        if not select.select([pulse.fd], [], [], 1)[0]:
            raise RuntimeError("No attending console")
        pulse.check()

    def attend() -> None:
        if pulse is None:
            raise RuntimeError("No foreground console")
        pulse.check()
        if not drive.start and time.monotonic() - pulse.start > (15 if rich else 3):
            raise TimeoutError("Authorization expired before entry")

    # Book once even on failure. Never infer cooling or resume a request.
    pending: Path = root / "operation.pending"
    reservation: Row = {
        "wall_ns": time.time_ns(),
        "reserved_s": plan["seconds"] + 1,
        "digest": plan["digest"],
        "capture": os.environ["OASIS_CAPTURE_DIR"] if rich else str(root),
        "recording": "research" if rich else "operational",
        "session": time.time_ns(),
    }
    if resident is not None:
        assert commit is not None and local is not None
        local()
        reservation.update(
            session=resident["session"],
            resident=resident["resident"],
            supervision="dualsense",
        )
        if "drive" in msg:
            reservation["prepared_ns"] = time.time_ns()
            resident.update(
                prepared_ns=reservation["prepared_ns"],
                digest=reservation["digest"],
                reserved_s=reservation["reserved_s"],
                launch="not_sent",
                dispatch_attempted=False,
            )
        else:
            commit(reservation)
        msg["resident"] = resident["resident"]
    msg.update(session=reservation["session"], recording=reservation["recording"])
    from oasis_control.cli.resident import durable

    owner: Path = root / str(msg["session"])
    durable(pending, reservation, exclusive=True)
    if pulse:
        attend()
    elif resident is not None and "drive" in msg:
        # A crash after committing intent is ambiguous. Never infer that a
        # missing reply or missing diagnostic file proves no delivery.
        owner.mkdir(mode=0o700)
        try:
            durable(
                root / f"request-{resident['resident']}.json",
                dict(
                    resident,
                    stage="dispatch_pending",
                    launch="unknown",
                    dispatch_attempted=None,
                ),
            )
            assert commit is not None and local is not None
            local()
            commit(reservation)
            deadline: float = check_reserved_drive(
                root, s, reservation, resident["accepted"], audit=audit
            )
            local()
            if time.monotonic() >= deadline:
                raise TimeoutError("Expired local launch")
            msg["launch_deadline"] = deadline
        except Exception:
            owner.rmdir()
            raise
        resident.update(
            stage="dispatch_attempted", launch="attempted", dispatch_attempted=True
        )
    elif time.monotonic() - reservation["accepted"] >= DISPATCH:
        raise TimeoutError("Reservation commit expired")
    files: list[str] = ["owner.jsonl", "park.json"]
    try:
        if rich:
            capture(root, reader, msg, drive.step, attend)
        else:
            if "drive" not in msg:
                owner.mkdir(mode=0o700)
                if (
                    resident
                    and not 0 <= time.monotonic() - reservation["accepted"] < DISPATCH
                ):
                    raise TimeoutError("Expired local launch")
            operate(root, msg, drive, pulse, local)
        if drive.stopped:
            result: Row = {
                "session": msg["session"],
                "stopped": drive.stopped,
                "timed_laps": drive.laps,
                "parked_mm": None,
            }
            files.remove("park.json")
            files.append("closure.json")
            (owner / "closure.json").write_text(
                json.dumps(dict(result, failure=None, errors=[]))
            )
        elif not drive.terminal or drive.index != len(drive.legs):
            raise RuntimeError("No automatic return")
    finally:
        closure: Cleanup = Cleanup()
        if not drive.stopped and drive.terminal and drive.index == len(drive.legs):
            with closure.attempt("terminal verification"):
                proof: Row = {}
                result = {
                    "session": msg["session"],
                    "timed_laps": (
                        drive.laps
                        if any(l["kind"] in ("flying", "cruise") for l in drive.legs)
                        else 0
                    ),
                    "parked_mm": (
                        verify(
                            root,
                            request["policy"],
                            msg["session"],
                            evidence=proof,
                            previous=drive.stripe if drive.stripe.enabled else None,
                        )
                        if drive.mission or drive.stripe.enabled
                        else (
                            verify(
                                root,
                                request["policy"],
                                msg["session"],
                                evidence=proof,
                                registration=drive.local_registration,
                            )
                            if drive.local is True
                            and drive.local_registration is not None
                            else verify(root, request["policy"], msg["session"])
                        )
                    ),
                }
                if drive.stripe.enabled:
                    result.update(registration=stripe.DIGEST, rest_proof=proof)
                if drive.local is True and drive.local_registration is not None:
                    result.update(
                        registration=drive.local_registration,
                        rest_proof=proof,
                        rear_contact_m=result["parked_mm"] * 0.001,
                    )
                if drive.local is True and (
                    drive.local_rest is None
                    or abs(result["parked_mm"] - drive.local_rest)
                    > request["policy"]["spread_mm"]
                ):
                    raise RuntimeError("Independent rest does not match the local stop")
                if drive.mission:
                    endpoint: float | None = drive.mission.endpoint
                    if (
                        endpoint is not None
                        and abs(result["parked_mm"] - endpoint * 1000)
                        > request["policy"]["spread_mm"]
                    ):
                        raise RuntimeError("Independent Station endpoint disagreement")
                    result.update(
                        error_m=result["parked_mm"] / 1000
                        - sum(request["policy"]["park_mm"]) / 2000,
                        corrections=int(drive.mission.correcting),
                        station_installation=request["policy"]["station_installation"],
                        rear_m=drive.mission.dock.rear(result["parked_mm"] / 1000),
                        rear_error_m=drive.mission.dock.rear(result["parked_mm"] / 1000)
                        - drive.mission.dock.goal,
                        shared_m=drive.mission.dock.shared,
                        **proof,
                    )
                (owner / "park.json").write_text(json.dumps(result))
        if rich:
            folder: Path = Path(os.environ["OASIS_CAPTURE_DIR"]) / str(msg["session"])
            with closure.attempt("archive integrity"):
                check_archive(folder)
            for filename in (
                "events.jsonl",
                "reader.log",
                "microphone/audio.json",
                "microphone/audio.jsonl",
            ):
                with closure.attempt(filename):
                    files.append(Path(filename).name)
                    shutil.copyfile(folder / filename, owner / Path(filename).name)
        if closure.errors or closure.original is not None:
            with closure.attempt("closure log"):
                (owner / "closure.json").write_text(
                    json.dumps(
                        {
                            "failure": repr(closure.original),
                            "errors": [
                                [label, repr(exc)] for label, exc in closure.errors
                            ],
                        }
                    )
                )
        closure.finish()
    if "drive" not in msg:
        booking.archive(owner, files)
    return result


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest="action", required=True)
    subs.add_parser("preview-station", allow_abbrev=False)
    mission = subs.add_parser("station", allow_abbrev=False)
    mission.add_argument("--route", required=True)
    mission.add_argument("--resident", required=True, action="append")
    subs.add_parser("last", allow_abbrev=False)
    monitor = subs.add_parser("attach", allow_abbrev=False)
    monitor.add_argument("identifier", nargs="?")
    subs.add_parser("configuration", allow_abbrev=False)
    for action in ("drive", "preview-drive"):
        sub = subs.add_parser(action, allow_abbrev=False)
        sub.add_argument(
            "--configuration", help="Require this exact speed assembly digest"
        )
        sub.add_argument(
            "--commissioning",
            action="store_true",
            help="Select a supervised speed trial or local pulse",
        )
        sub.add_argument(
            "--reverse", action="store_true", help="Explicit Station-local reverse only"
        )
        sub.add_argument(
            "--pulse-ms", type=int, help="One non-renewable local movement"
        )
        speed = sub.add_mutually_exclusive_group()
        speed.add_argument("--pwm", type=int)
        speed.add_argument("--program", help="Inline profile JSON from Mac console")
        speed.add_argument("--voltage", type=float)
        speed.add_argument("--speed", type=float, help="Forward speed in m/s")
        sub.add_argument(
            "--ambient",
            action="store_true",
            help="Use existing light without requesting Aux",
        )
        goal = sub.add_mutually_exclusive_group()
        goal.add_argument("--seconds", type=int)
        goal.add_argument("--laps", type=int)
        if action == "drive":
            sub.add_argument("--attended", action="store_true", required=True)
            sub.add_argument("--resident", action="append", required=True)
    for action in ("status", "prepare", "lap", "laps", "park", "stop", "observe"):
        sub = subs.add_parser(action, allow_abbrev=False)
        if action in ("laps", "observe"):
            sub.add_argument("count", type=int)
        if action in ("lap", "laps"):
            sub.add_argument("--pwm", type=int)
            mode = sub.add_mutually_exclusive_group(required=True)
            mode.add_argument("--resident", metavar="REQUEST_ID", action="append")
            mode.add_argument("--research", action="store_true")
        elif action == "observe":
            sub.add_argument("--research", action="store_true")
        if action in ("lap", "laps", "observe"):
            sub.add_argument("--attended", action="store_true", required=True)
    a: argparse.Namespace = parser.parse_args()
    root: Path = Path(os.environ["OASIS_STATION_DIR"])
    if a.action == "preview-station":
        from oasis_control.cli.return_station import inspect

        print(json.dumps(inspect(root), allow_nan=False))
        return
    if a.action == "station":
        from oasis_control.cli.resident import submit

        if len(a.resident) != 1 or not a.resident[0]:
            parser.error("One resident ID required")
        cruise.station_route(root, a.route)
        submit(root, a.route, a.resident[0])
        return
    if a.action == "configuration":
        config: Row = production.configuration()
        if send(root, {"action": "status"}).get("configuration") != config:
            raise ValueError("Loaded controller configuration differs")
        print(json.dumps(config))
        return
    if a.action in ("drive", "preview-drive"):
        flags: list[str] = [arg.partition("=")[0] for arg in sys.argv[2:]]
        if any(
            flags.count(flag) > 1
            for flag in (
                "--reverse",
                "--pulse-ms",
                "--pwm",
                "--voltage",
                "--speed",
                "--commissioning",
            )
        ):
            parser.error("Duplicate direction or magnitude")
        if a.configuration is not None:
            if a.speed is None:
                raise ValueError("Configuration requires speed")
            production.configuration(a.configuration)
        from oasis_control.cli.resident import submit

        key_drive: str
        if a.program is not None:
            if (
                a.ambient
                or a.seconds is not None
                or a.laps is not None
                or a.commissioning
                or a.reverse
                or a.pulse_ms is not None
                or len(a.program) > 8192
            ):
                parser.error("Expected one bounded program with no overrides")
            key_drive = cruise.program_key(root, json.loads(a.program))
        else:
            try:
                key_drive = cruise.select(
                    root,
                    a.pwm,
                    a.voltage,
                    a.seconds,
                    a.laps,
                    ambient=a.ambient,
                    speed=a.speed,
                    commissioning=a.commissioning,
                    reverse=a.reverse,
                    pulse_ms=a.pulse_ms,
                )
            except ValueError as error:
                if a.action == "preview-drive" and (
                    a.reverse or a.pulse_ms is not None
                ):
                    diagnostic: Row = {
                        "ready": False,
                        "blocked": str(error),
                        "direction": "reverse" if a.reverse else "forward",
                        "pwm": a.pwm,
                        "pulse_ms": a.pulse_ms,
                        "trial": a.commissioning,
                    }
                    try:
                        snapshot: Row = survey(root)
                        diagnostic["feasibility"] = feasibility.evaluate(
                            snapshot, diagnostic, time.time_ns()
                        )
                    except (ValueError, RuntimeError, OSError) as issue:
                        diagnostic["observation_error"] = str(issue)
                    print(json.dumps(diagnostic))
                    return
                parser.error(str(error))
        route: Row = cruise.itinerary(root, key_drive)
        if a.action == "preview-drive":
            preview_result: Row = {
                **route["drive"],
                "route": route["route"],
                "operation": key_drive,
                "ready": False,
            }
            if cruise.fixed(key_drive) or "pulse_ms" in route["drive"]:
                preview_result.update(requested_voltage_v=a.voltage)
            passive: Row | None = None
            try:
                if "visits" in route:
                    preview_result["steps"] = [
                        [route["route"][i], leg["ms"], leg["plane"]]
                        for i, leg in zip(route["visits"], route["legs"])
                        if leg["kind"] == "program"
                    ]
                if "pulse_ms" in route["drive"]:
                    # Size the external recorder from the whole resident
                    # budget. Keep the approved request and digest intact.
                    preview_result["max_s"] = route["seconds"]
                    passive = survey(root)
                    if passive.get("source_evidence") and passive.get("supervisor"):
                        progress: Row = {}
                        preflight(root, passive, lambda: None, progress, route["stops"])
                        preview_result["preflight_samples"] = len(progress["samples"])
                checked: Row = send(
                    root,
                    {
                        "action": "preview",
                        "drive": key_drive,
                        "digest": cruise.digest(route),
                        "resident_preview": True,
                        **(
                            {"next_frame": True}
                            if key_drive.startswith(("drive-j1-", "drive-station-"))
                            or cruise.fixed(key_drive)
                            else {}
                        ),
                    },
                )
                if "source_evidence" in checked:
                    preview_result["source_evidence"] = checked["source_evidence"]
                    if (
                        "pulse_ms" in route["drive"]
                        and passive
                        and passive.get("source_evidence")
                        and passive.get("supervisor")
                    ):
                        pin_sources(checked, progress)
                        if (
                            checked["generation"] != passive["generation"]
                            or checked["supervisor"] != passive["supervisor"]
                        ):
                            raise RuntimeError("Preview superseded")
                if "pulse_ms" in route["drive"]:
                    screen_ns: int = time.time_ns()
                    if "source_evidence" in checked:
                        checked["source_evidence"]["client_screen_ns"] = screen_ns
                    preview_result.update(
                        rear_m=checked.get("view", {}).get("rear_m"),
                        feasibility=feasibility.evaluate(
                            checked, route["drive"], screen_ns
                        ),
                    )
                display_view: Row = checked.get("view", {})
                if cruise.fixed(key_drive):
                    display_view = cruise.fixed_view(
                        route, display_view, time.time_ns()
                    )
                    preview_result.update(
                        direction="forward",
                        optical=departure.location(checked, time.time_ns()),
                        departure_check="Station rest or exact color at verified zero",
                    )
                    try:
                        preview_result["optical_origin"] = departure.origin(
                            checked, time.time_ns(), attended=True
                        )
                    except ValueError as reason:
                        # Cold previews can precede subscription discovery
                        preview_result["optical_wait"] = str(reason)
                    pose: Row = preview_result.get("optical_origin", {})
                    local_rear: float | None = display_view.get("rear_m")
                    preview_result["feasibility"] = {
                        "direction": "forward",
                        "source": (
                            "Station stripe"
                            if local_rear is not None
                            else ("exact color" if pose else None)
                        ),
                        "rear_mm": (
                            1000 * local_rear if local_rear is not None else None
                        ),
                        "rear_chainage_m": pose.get("rear_m"),
                        "allowance_m": pose.get("allowance_m"),
                        "covariance": pose.get("covariance"),
                        "available_mm": None,
                        "powered_mm": None,
                        "stopping_mm": None,
                        "margin_mm": None,
                        "dispatch_deadline_ms": DISPATCH * 1000,
                        "firmware_timeout_ms": 250,
                        "status": "conditional",
                        "limiting": "Cruise requires fresh direct rest at zero and continuous supervision. No fixed displacement or coast bound.",
                    }
                idle(checked, None, time.time_ns())
                checked_plan: Row = checked["plan"]
                if (
                    checked_plan["request"] != route
                    or checked_plan["digest"] != cruise.digest(route)
                    or not checked["resident_available"]
                    or not checked.get("stop_path")
                    or not checked["sources_ready"]
                    or not live(checked, time.time_ns())
                    or not supported(
                        checked["view"]["ns"], time.time_ns(), route["policy"]
                    )
                ):
                    raise RuntimeError(
                        "Cruise preview unavailable" + source_failure(checked)
                    )
                Operation(route)
                preview_result.update(
                    stop_path=checked["stop_path"],
                    generation=checked["generation"],
                    digest=checked_plan["digest"],
                    issues=checked_plan["issues"],
                    rear_m=display_view.get("rear_m"),
                )
                cruise.check_drive(root, route)
                if checked_plan["issues"]:
                    raise ValueError(
                        f"Station admission issues {checked_plan['issues']}"
                    )
                preview_result["departure_view"] = departure_view(
                    checked["view"], route["policy"]
                )
                if route["drive"].get("global_departure"):
                    preview_result["global_rest"] = departure.origin(
                        checked, time.time_ns()
                    )
                if "visits" in route:
                    check_program(checked, route)
                    if route["drive"].get("entry"):
                        preview_result["global_rest"] = departure.origin(
                            checked,
                            time.time_ns(),
                            route["drive"]["entry"]["origin_mm"],
                        )
                if "pulse_ms" in route["drive"]:
                    feasibility.require(preview_result["feasibility"])
                    if "contact" in checked["view"] and not admission_age(
                        checked["view"].get("ns"), time.time_ns()
                    ):
                        raise ValueError(
                            "Stale Station T0 observation at final validation"
                        )
                preview_result.update(ready=True, max_s=route["seconds"])
            except (RuntimeError, ValueError, OSError, KeyError) as error:
                preview_result["blocked"] = str(error)
                # An early owner refusal (e.g. latched B) can omit its view.
                # Use the original passive exposure only for diagnosis.
                if passive is not None and "feasibility" not in preview_result:
                    try:
                        preview_result.update(
                            rear_m=passive.get("view", {}).get("rear_m"),
                            observation_source="passive survey",
                            feasibility=feasibility.evaluate(
                                passive, route["drive"], time.time_ns()
                            ),
                        )
                    except (KeyError, TypeError, ValueError) as issue:
                        preview_result["observation_error"] = str(issue)
                if cruise.fixed(key_drive) and "feasibility" in preview_result:
                    preview_result["feasibility"].update(
                        status="blocked", limiting=str(error)
                    )
            if "source_evidence" in preview_result:
                preview_result["source_evidence"][
                    "client_validation_ns"
                ] = time.time_ns()
            print(json.dumps(preview_result))
            return
        if len(a.resident) != 1 or not a.resident[0]:
            parser.error("Expected one resident request ID")
        submit(root, key_drive, a.resident[0])
        return
    if a.action == "last":
        from oasis_control.train.withdrawal import failure_lines

        saved: str = (root / "resident-last.json").read_text()
        print(saved)
        for line in failure_lines(root, json.loads(saved)):
            print(line, file=sys.stderr)
        return
    if a.action == "attach":
        from oasis_control.cli.resident import follow

        follow(root, a.identifier, control=0 if a.identifier else None)
        return
    if a.action in ("status", "stop"):
        reply: Row = send(root, {"action": a.action})
        if a.action == "stop":
            session: int | None = reply.get("session") if reply.get("pending") else None
            until: float = time.monotonic() + 2
            while reply.get("pending") and time.monotonic() < until:
                reply = send(root, {"action": "status"})
            withdrawn(reply, session, time.time_ns())
        print(json.dumps(reply))
        return
    if a.action == "park":
        state: Row = send(root, {"action": "park", "current_drive": True})
        if (
            state.get("drive")
            and state.get("pending")
            and state.get("return_requested")
        ):
            print(json.dumps({"return_requested": state["session"]}))
            return
        if state["autonomous"]:
            if state.get("operation_version") != 3 or not state.get("operation"):
                raise RuntimeError("No routine return available")
            response: Row = send(root, {"action": "park", "session": state["session"]})
            if (
                not response.get("return_requested")
                or response["session"] != state["session"]
            ):
                raise RuntimeError("Return not acknowledged")
            print(json.dumps({"return_requested": state["session"]}))
            return
    key: str = select_route(a.action, getattr(a, "count", 1), getattr(a, "pwm", None))
    if a.action in ("lap", "laps") and not a.research:
        if len(a.resident) != 1 or not a.resident[0]:
            parser.error("Expected one resident request ID")
        from oasis_control.cli.resident import submit

        submit(root, key, a.resident[0])
        return
    s: Row = prepare(root, key)
    if a.action == "prepare":
        print(json.dumps(s))
    elif a.action == "park":
        print(json.dumps({"parked_mm": verify(root, s["plan"]["request"]["policy"])}))
    else:
        print(json.dumps(execute(root, s, a.research)), flush=True)


if __name__ == "__main__":
    main()
