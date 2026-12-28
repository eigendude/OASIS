# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One Station service child. There is no console I/O in the decision loop."""

from __future__ import annotations

import json
import os
import re
import secrets
import select
import socket
import subprocess
import sys
import time
from collections.abc import Callable
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

from oasis_control.cli.station_electrical import send
from oasis_control.measurement.support import Row
from oasis_control.train import booking
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train.experiment import AUX_MARGIN
from oasis_control.train.failures import Cleanup
from oasis_control.train.vision import live as camera_live


def durable(path: Path, value: Row, *, exclusive: bool = False) -> None:
    """Replace a small record without exposing partially written JSON."""
    temp: Path = path.with_suffix(".new")
    with temp.open("w") as stream:
        json.dump(value, stream, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    if exclusive:
        try:
            os.link(temp, path)
        finally:
            temp.unlink()
    else:
        os.replace(temp, path)
    sync_parent(path)


def sync_parent(path: Path) -> None:
    fd: int = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class Ticket:
    """A unique console request ID maps permanently to one Station session."""

    def __init__(self, root: Path, identifier: str, key: str) -> None:
        if not re.fullmatch("[a-z0-9][a-z0-9-]{0,63}", identifier):
            raise ValueError("Invalid resident request ID")
        self.root: Path = root
        self.identifier: str = identifier
        self.key: str = key
        self.path: Path = root / f"request-{identifier}.json"
        self.current: Path = root / "resident-current.json"

    def create(self) -> bool:
        if os.path.lexists(self.path):
            if self.read()["operation"] != self.key:
                raise ValueError("Request ID already bound to a different route")
            return False
        session: int = time.time_ns()
        record: Row = {
            "resident": self.identifier,
            "session": session,
            "operation": self.key,
            "supervision": "dualsense",
            "outcome": "preparing",
            "evidence": str(self.root / str(session)),
        }
        if self.key.startswith("drive-"):
            record.update(stage="prepared", aux={"result": "not_started"})
        # The single resident publishes its recovery pointer first. Either
        # side of the second commit can be recovered without an empty ticket.
        durable(self.current, record, exclusive=True)
        durable(self.path, record, exclusive=True)
        return True

    def read(self) -> Row:
        return json.loads(self.path.read_bytes())

    def finish(self, record: Row) -> None:
        if "stage" in record:
            record["last_stage"] = record["stage"]
            record["stage"] = "closed"
        record["closed_ns"] = time.time_ns()
        durable(self.path, record)
        durable(self.root / "resident-last.json", record)
        self.current.unlink(missing_ok=True)
        sync_parent(self.current)


def recover(root: Path) -> None:
    """Record interruption only. Never start a route or consume a booking."""
    current: Path = root / "resident-current.json"
    if current.exists():
        record: Row = json.loads(current.read_bytes())
        ticket: Ticket = Ticket(root, record["resident"], record["operation"])
        prior: Row = ticket.read() if ticket.path.exists() else record
        if any(prior[k] != record[k] for k in ("operation", "session", "resident")):
            raise RuntimeError("Conflicting Station ticket")
        if "closed_ns" not in prior:
            prior.update(
                outcome="interrupted",
                operation_outcome="interrupted",
                aux=prior.get("aux", {"result": "unverified"}),
                failure="Station worker restarted",
            )
            if prior.get("stage") in ("prepared", "accepted"):
                prior.update(
                    launch="not_sent", booking="not_started", dispatch_attempted=False
                )
            ticket.finish(prior)
        else:
            durable(root / "resident-last.json", prior)
            current.unlink()
            sync_parent(current)


def write_line(peer: socket.socket, value: Row) -> None:
    peer.sendall(json.dumps(value, allow_nan=False).encode() + b"\n")


def read_line(peer: socket.socket, timeout: float) -> Row:
    end: float = time.monotonic() + timeout
    data: bytes = b""
    while not data.endswith(b"\n"):
        left: float = end - time.monotonic()
        if left <= 0 or len(data) >= 8192:
            raise TimeoutError("Invalid or late console packet")
        peer.settimeout(left)
        part: bytes = peer.recv(8192 - len(data))
        if not part:
            raise ConnectionError("Console closed before acceptance")
        data += part
    value: Row = json.loads(data)
    if not isinstance(value, dict):
        raise ValueError("Expected one request")
    return value


def confirm(peer: socket.socket, proposal: Row) -> None:
    """A single automatic round trip fences stale SSH startup and lost stdin."""
    challenge: Row = {**proposal, "challenge": secrets.token_hex(16)}
    start: float = time.monotonic()
    write_line(peer, challenge)
    answer: Row = read_line(peer, 0.2)
    stamp: int = answer.pop("stamp_ns", 0)
    if (
        answer != challenge
        or type(stamp) is not int
        or not -50_000_000 < time.time_ns() - stamp < 200_000_000
        or time.monotonic() - start >= 0.2
        or select.select([peer], [], [], 0)[0]
    ):
        raise RuntimeError("Expired or disconnected launch request")


@contextmanager
def lighting(record: Row) -> Iterator[Callable[[], None]]:
    """The Station helper releases its own interval on EOF or timeout."""
    if record.get("drive", {}).get("ambient") is True:
        # No helper, hold or restoration. Room state is independently observed
        record["aux"] = {"result": "not_requested"}
        yield lambda: None
        return
    # Keep the existing setup/cleanup margin within the helper's one-hour bound.
    hold: int = record.get("max_s", 420) + AUX_MARGIN
    command: list[str] = [
        sys.executable,
        "-sBP",
        str(Path.home() / ".local/bin/oasis-train-aux"),
        "hold",
        "--station",
        "--seconds",
        str(hold),
    ]
    status: Row = {"result": "unverified"}
    record["aux"] = status
    proc: subprocess.Popen[bytes] = subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        bufsize=0,
    )
    assert proc.stdout and proc.stdin

    def check() -> None:
        if proc.poll() is not None:
            raise RuntimeError("Aux hold ended")

    try:
        limit: float = time.monotonic() + 90
        buffer: bytes = b""
        while (
            b"Aux ready (turned on). Enter to release" not in buffer.split(b"\n")[:-1]
        ):
            if b"Aux ready (already on). Enter to release" in buffer.split(b"\n")[:-1]:
                status["result"] = "already_on"
                if not record.get("drive"):
                    raise RuntimeError("Aux already owned")
                # The helper holds its exclusive lock but owns no transition.
                # Require normal origin, camera and liveness checks throughout.
                break
            check()
            wait: float = limit - time.monotonic()
            if (
                wait <= 0
                or len(buffer) > 4096
                or not select.select([proc.stdout], [], [], wait)[0]
            ):
                raise TimeoutError("Aux readiness timeout")
            part: bytes = os.read(proc.stdout.fileno(), 4096)
            if not part:
                raise RuntimeError("Aux unavailable")
            buffer += part
        time.sleep(1)
        check()
        yield check
    finally:
        cleanup: Cleanup = Cleanup()
        with cleanup.attempt("Aux restoration"):
            try:
                # Allow discovery, final ownership checks, service reply
                # and up to 60 seconds of retained state verification.
                out, _ = proc.communicate(input=b"\n", timeout=120)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.communicate()
                status.update(result="timeout", exit_code=proc.returncode)
                raise
            lines: list[bytes] = (buffer + out).splitlines()
            status.update(
                exit_code=proc.returncode,
                detail=(buffer + out)[-512:].decode(errors="replace"),
            )
            if status["result"] == "already_on":
                if proc.returncode != 0 or b"Aux restored off" in lines:
                    status["result"] = "unverified"
                    raise RuntimeError("Unexpected exit from passive Aux hold")
            elif proc.returncode == 0 and b"Aux restored off" in lines:
                status["result"] = "restored_off"
                record["aux_off"] = True
            elif proc.returncode == 0 and any(
                line.startswith(b"Aux preserved ") for line in lines
            ):
                status["result"] = "state_changed"
            elif b"Aux ready (already on). Enter to release" in lines:
                status["result"] = "already_on"
            else:
                raise RuntimeError("Aux restoration unverified")
        cleanup.finish()


def run_request(root: Path, peer: socket.socket, request: Row) -> None:
    from oasis_control.cli.train import _preview
    from oasis_control.cli.train import execute
    from oasis_control.cli.train import lookup
    from oasis_control.cli.train import preflight
    from oasis_control.cli.train import prepare
    from oasis_control.cli.train import withdrawn

    # Age at intake, before creating any durable files. Dispatch still
    # requires a fresh challenge after all drive preparation.
    received: float = time.monotonic()
    ticket: Ticket = Ticket(root, request["resident"], request["operation"])
    if not ticket.create():
        write_line(peer, ticket.read())
        return
    audit: Row = {}
    record: Row = ticket.read()
    record.update(aux={"result": "not_started"}, operation_outcome="refused")
    try:
        if (
            request.get("attended") is not True
            or not 0 <= received - request["sent"] < 1
        ):
            raise RuntimeError("Stale or unauthorized request")
        key: str = ticket.key
        if key.startswith("drive-"):
            cruise.guard(root, ticket.identifier)
            route: Row = cruise.itinerary(root, key)
            record.update(drive=route["drive"], max_s=route["seconds"])
        elif not re.fullmatch(r"laps?(-[0-9]+){0,2}", key):
            raise ValueError("Unsupported resident operation")
        digest: str = lookup(root, key)
        initial: Row = send(root, {"action": "status"})
        if (
            initial["pending"]
            or initial["estop"]
            or initial["autonomous"]
            or initial["manual_owner"]
        ):
            raise RuntimeError("Station unavailable")
        if "drive" in record:
            record["aux"] = {
                "result": (
                    "not_requested" if record["drive"].get("ambient") else "unverified"
                )
            }
            durable(ticket.path, record)
        pulse: bool = "pulse_ms" in record.get("drive", {}) or bool(
            record.get("drive", {}).get("station")
        )
        if pulse:
            audit.update(
                resident=ticket.identifier,
                session=record["session"],
                before_aux_ns=time.time_ns(),
            )
        with lighting(record) as check:
            if pulse:
                audit["aux_ready_ns"] = time.time_ns()
                if record["drive"].get("station"):
                    from oasis_control.cli.train import survey

                    survey(root)
                preflight(root, initial, check, audit, route["stops"])
                state: Row = _preview(root, key, digest, True, audit=audit)
            else:
                state = prepare(root, key, resident=True)
            if (
                state["plan"]["digest"] != digest
                or state["generation"] != initial["generation"]
                or (
                    pulse
                    and any(
                        state[k] != initial[k]
                        for k in ("supervisor", "firmware_direction")
                    )
                )
            ):
                raise RuntimeError("Admission superseded")

            record["stop_path"] = state["stop_path"]
            if "drive" in record:
                record.update(
                    generation=state["generation"], max_s=state["plan"]["seconds"]
                )

            def commit(reservation: Row) -> None:
                if (
                    "drive" in record
                    and not 0 <= time.monotonic() - request["sent"] < 100
                ):
                    raise TimeoutError("Drive preparation exceeded 100 s")
                confirm(
                    peer,
                    {
                        **record,
                        "digest": digest,
                        "reserved_s": reservation["reserved_s"],
                    },
                )
                accepted: float = time.monotonic()
                accepted_ns: int = time.time_ns()
                record.update(
                    outcome="accepted",
                    operation_outcome="accepted",
                    digest=digest,
                    accepted_ns=accepted_ns,
                    reserved_s=reservation["reserved_s"],
                )
                if "drive" in record:
                    record.update(
                        stage="accepted",
                        launch="not_sent",
                        dispatch_attempted=False,
                        accepted=accepted,
                    )
                else:
                    reservation.update(accepted=accepted, accepted_ns=accepted_ns)
                    durable(ticket.path, record)
                # Acceptance is final even if the reply is lost
                try:
                    peer.setblocking(False)
                    write_line(peer, record)
                except OSError:
                    pass
                peer.close()

            try:
                result: Row = execute(
                    root,
                    state,
                    False,
                    resident=record,
                    commit=commit,
                    local=check,
                    **({"audit": audit} if pulse else {}),
                )
                record.update(result)
            finally:
                if record.get("accepted_ns") and record.get("launch") != "not_sent":
                    cleanup: Cleanup = Cleanup()
                    with cleanup.attempt("terminal owner verification"):
                        after: Row = send(root, {"action": "status"})
                        if after.get("session") != record["session"]:
                            raise RuntimeError("No matching terminal owner evidence")
                        record["owner"] = {
                            k: after.get(k)
                            for k in (
                                "reason",
                                "zero_ns",
                                "stop_ns",
                                "protected",
                                "estop",
                                "journal_error",
                                "laps",
                                "lap_count",
                                "failure_kind",
                                "positive_pwm",
                                "observed_pwm",
                                "owner_accepted",
                                "motion",
                                "mission",
                                "direction",
                                "transition",
                                "selected_ns",
                                "verified_ns",
                                "issued_ns",
                                "feasibility",
                                "pulse_timing",
                                "powered_ns",
                                "polarity_ns",
                                "off_ns",
                                "rest_mm",
                                "rest_ns",
                                "origin_mm",
                                "firmware_direction",
                                "diagnostic_loss",
                                "diagnostic_error",
                            )
                        }
                        withdrawn(after, record["session"], time.time_ns())
                        record["withdrawn"] = True
                        if record.get("drive") and "owner_accepted" in after:
                            booking.terminal(root, record, after)
                            record["stage"] = "withdrawn"
                            if (
                                record.get("operation_outcome") == "accepted"
                                and "failure" not in record
                                and (record.get("stopped") or "parked_mm" in record)
                            ):
                                booking.archive(
                                    root / str(record["session"]),
                                    [
                                        "terminal.json",
                                        (
                                            "closure.json"
                                            if record.get("stopped")
                                            else "park.json"
                                        ),
                                    ],
                                )
                                record["booking"] = "archived"
                    cleanup.finish()
            record["operation_outcome"] = "completed"
        record.update(outcome="completed")
    except Exception as error:
        if record["operation_outcome"] == "accepted":
            record["operation_outcome"] = "failed"
        record.update(
            outcome="failed" if record.get("accepted_ns") else "refused",
            failure=repr(error),
            notes=getattr(error, "__notes__", []),
        )
        if record.get("launch") == "not_sent":
            # The coordinator checks the closed ticket, pending file and
            # live zero before archiving. There is no owner to withdraw.
            record.update(booking="not_started")
        elif record.get("drive") and record["operation_outcome"] == "failed":
            # Never reconcile on a preview, a duplicate ID or worker recovery
            try:
                if not record.get("withdrawn") or not record["owner"]["protected"]:
                    raise ValueError("No verified protective withdrawal")
                terminal: Row = send(root, {"action": "status"})
                withdrawn(terminal, record["session"], time.time_ns())
                booking.reconcile(root, record, terminal)
                record["booking"] = "archived"
            except Exception as problem:
                record.update(booking="unresolved", booking_error=repr(problem))
    finally:
        # Keep diagnostics out of the console challenge and launch deadline.
        # Never let a diagnostic write prevent closure of the actual ticket.
        if audit:
            path: Path = root / f"admission-{ticket.identifier}.json"
            try:
                durable(path, audit, exclusive=True)
                record["admission"] = path.name
            except (OSError, TypeError, ValueError) as problem:
                record["admission_error"] = repr(problem)
        ticket.finish(record)
    if peer.fileno() >= 0:
        write_line(peer, record)


def serve(root: Path) -> None:
    """Lifetime belongs to the control service. No durable work queue."""
    recover(root)
    path: Path = root / "resident.sock"
    path.unlink(missing_ok=True)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
        server.bind(str(path))
        server.listen(0)
        while True:
            peer, _ = server.accept()
            with peer:
                try:
                    request: Row = read_line(peer, 1)
                    run_request(root, peer, request)
                except (
                    ValueError,
                    KeyError,
                    RuntimeError,
                    OSError,
                    TypeError,
                ) as error:
                    if peer.fileno() >= 0:
                        try:
                            write_line(peer, {"error": repr(error)})
                        except OSError:
                            pass


def query(root: Path, identifier: str | None) -> Row:
    """Use saved results even if the original owner has exited."""
    if not identifier:
        current: Path = root / "resident-current.json"
        if not current.exists():
            return json.loads((root / "resident-last.json").read_bytes())
        identifier = json.loads(current.read_bytes())["resident"]
    record: Row = Ticket(root, identifier, "").read()
    if "closed_ns" not in record:
        try:
            state: Row = send(root, {"action": "status"})
        except TimeoutError:
            # Passive display only. Pin follow() to this ticket, without
            # replaying a launch, renewal or any earlier live measurement.
            record = Ticket(root, identifier, "").read()
            if "closed_ns" not in record:
                record["monitor"] = "Status timed out. Live state unknown."
            return record
        if state.get("session") == record["session"]:
            if "owner_accepted" in state:
                record["stage"] = (
                    "withdrawn"
                    if state.get("zero_ns") and not state.get("pending")
                    else (
                        "powered"
                        if state.get("positive_pwm")
                        else (
                            "owner_accepted"
                            if state.get("owner_accepted")
                            else "dispatch_attempted"
                        )
                    )
                )
                record["dispatch_attempted"] = True
                record["launch"] = "attempted"
            record["live"] = {
                k: state.get(k)
                for k in (
                    "phase",
                    "confirmed_ns",
                    "waiting",
                    "departure_cameras",
                    "leg",
                    "index",
                    "pwm",
                    "programmed",
                    "mission",
                    "direction",
                    "transition",
                    "pulse_timing",
                    "firmware_direction",
                    "rest_mm",
                    "laps",
                    "lap_count",
                    "elapsed_s",
                    "volts",
                    "feed",
                    "feed_age",
                    "speed_m_s",
                    "regulation",
                    "travel",
                    "gate",
                    "fault",
                    "remaining_s",
                    "cruise_deadline",
                    "stop_channel",
                    "protected",
                    "journal_error",
                    "estop",
                    "manual_owner",
                    "reason",
                    "zero_ns",
                    "return_requested",
                    "positive_pwm",
                    "observed_pwm",
                    "motion",
                    "owner_accepted",
                    "diagnostic_loss",
                    "diagnostic_error",
                    "diagnostics",
                )
            }
            if "departure_s" in (state.get("drive") or {}):
                record["live"]["optical"] = departure.location(state, time.time_ns())
            record["live"]["camera_live"] = camera_live(state, time.time_ns())
        if not state.get("resident_available", True):
            record.update(
                error="Worker unavailable. Inspect local withdrawal and booking"
            )
    return record


def follow(root: Path, identifier: str | None, *, control: int | None = None) -> None:
    """Observe one ticket. Only an explicit ETX can request withdrawal."""
    stopping: bool = False
    active: bool = False
    end: float = time.monotonic() + cruise.MAX_DRIVE_SECONDS + 220
    previous: object = None
    while time.monotonic() < end:
        result: Row = query(root, identifier)
        identifier = result["resident"]
        live: Row = result.get("live", {})
        signature: object = (
            result["outcome"],
            live.get("phase"),
            live.get("leg"),
            live.get("index"),
            live.get("observed_pwm"),
            live.get("laps"),
            (live.get("regulation") or {}).get("scan_ns"),
            live.get("estop"),
            bool(live.get("motion")),
            bool(live.get("diagnostic_error")),
            live.get("waiting"),
            live.get("return_requested"),
            live.get("confirmed_ns"),
            # Use the existing passive polls for live fixed-drive progress
            int(live.get("elapsed_s") or 0) // (1 if "optical" in live else 15),
            result.get("monitor"),
            result.get("error"),
        )
        if signature != previous:
            if "closed_ns" in result:
                from oasis_control.train.withdrawal import failure_lines

                for line in failure_lines(root, result):
                    print(line, file=sys.stderr, flush=True)
            print(json.dumps(result), flush=True)
            previous = signature
        if "closed_ns" in result or result.get("error"):
            if result["outcome"] != "completed":
                raise SystemExit(1)
            return
        # A Ctrl-C wakes the monitor immediately, independently of the
        # half-second display cadence. EOF is only loss of monitoring.
        if live:
            active = live.get("phase") == "run"
        if control is not None:
            if not select.select([control], [], [], 0.5)[0]:
                continue
            stopping = os.read(control, 1) == b"\x03"
            control = None
        if stopping and active:
            stopping = False
            try:
                reply: Row = send(
                    root, {"action": "stop", "session": result["session"]}
                )
                if reply.get("session") != result["session"] or reply.get(
                    "phase"
                ) not in ("withdrawal", "idle"):
                    raise RuntimeError("Unmatched stop")
            except (OSError, RuntimeError, ValueError):
                print(
                    "Stop unconfirmed. Use B immediately.", file=sys.stderr, flush=True
                )
            else:
                print(
                    "Station acknowledged stop. Checking zero.",
                    file=sys.stderr,
                    flush=True,
                )
            continue
        # An interrupt just after acceptance can precede owner acquisition
        time.sleep(0.05 if stopping else 0.5)
    raise TimeoutError("Monitor ended. Inspect Station")


def commit_response(peer: socket.socket, control: int) -> None:
    """Forward one launch response. An ETX vetoes even a coalesced commit."""
    if not select.select([control], [], [], 0.2)[0]:
        raise TimeoutError("No launch commit")
    packet: bytes = os.read(control, 8192)
    if b"\x03" in packet:
        peer.shutdown(socket.SHUT_WR)
        return
    if not packet.endswith(b"\n"):
        raise ConnectionError("Lost launch connection")
    if select.select([control], [], [], 0)[0]:
        if os.read(control, 1) == b"\x03":
            peer.shutdown(socket.SHUT_WR)
            return
        raise ConnectionError("Lost launch connection")
    peer.sendall(packet)


def submit(root: Path, key: str, identifier: str) -> None:
    """Bridge a single launch, then follow the same ticket until closure."""
    ticket: Ticket = Ticket(root, identifier, key)
    if ticket.path.exists():
        if ticket.read()["operation"] != key:
            raise ValueError("Conflicting request ID")
    else:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
            peer.settimeout(1)
            peer.connect(str(root / "resident.sock"))
            write_line(
                peer,
                {
                    "operation": key,
                    "resident": identifier,
                    "attended": True,
                    "sent": time.monotonic(),
                },
            )
            ready, _, _ = select.select([peer.fileno(), 0], [], [], 100)
            if 0 in ready or peer.fileno() not in ready:
                raise ConnectionError("Console lost before acceptance")
            proposal: Row = read_line(peer, 1)
            if "challenge" in proposal:
                print(json.dumps(proposal), flush=True)
                commit_response(peer, 0)
                # Lost acceptance is resolved exclusively by following this ID
                try:
                    proposal = read_line(peer, 3)
                except (ConnectionError, TimeoutError):
                    proposal = ticket.read()
            if proposal.get("error"):
                raise RuntimeError(proposal["error"])
    follow(root, identifier, control=0)
