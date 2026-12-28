# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Archive one local operation without granting motion."""

from __future__ import annotations

import json
import os
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train.experiment import ZERO
from oasis_control.train.programmed import programmed


def archive(owner: Path, files: list[str], *, interrupted: bool = False) -> None:
    """Keep the pending link until the session record and evidence are durable."""
    root: Path = owner.parent
    pending: Path = root / "operation.pending"
    name: str = "reservation.interrupted.json" if interrupted else "reservation.json"
    if (
        owner.is_symlink()
        or pending.is_symlink()
        or any(owner.glob("reservation*.json"))
    ):
        raise ValueError("Ambiguous reservation")
    for file in files:
        with (owner / file).open("rb") as stream:
            os.fsync(stream.fileno())
    target: Path = owner / name
    os.link(pending, target, follow_symlinks=False)
    for directory in (owner, root):
        descriptor: int = os.open(directory, os.O_RDONLY)
        try:
            if directory == root:
                if not pending.samefile(target):
                    raise ValueError("Reservation changed during closure")
                pending.unlink()
            os.fsync(descriptor)
        finally:
            os.close(descriptor)


def check_journal(path: Path, route: Row, ticket: Row, state: Row) -> None:
    """Bind the drained writer's counts to the header and final firmware scan."""
    # Bound reads to the same 1 MiB tail as fleet closure, even after a long run
    limit: int = 1 << 20
    with path.open("rb") as stream:
        size: int = os.fstat(stream.fileno()).st_size
        header: Row = json.loads(stream.readline(limit))
        start: int = stream.tell()
        stream.seek(max(start, size - limit))
        if stream.tell() != start:
            stream.readline()
        lines: list[bytes] = stream.readlines()
    request: Row = header["request"]
    if (
        size != state.get("journal_bytes")
        or not state.get("journal_rows")
        or header["plan"]["request"] != route
        or request["action"] != "run"
        or request["drive"] != ticket["operation"]
        or request["recording"] != "operational"
        or any(request[k] != ticket[k] for k in ("resident", "session", "digest"))
        or not lines
        or not lines[-1].endswith(b"\n")
    ):
        raise ValueError("Incomplete drive journal")
    final: Row = json.loads(lines[-1])
    last: Row = final["result"]
    if (
        last["phase"] != "idle"
        or last["pwm"] != 0
        or any(last[k] != ticket[k] for k in ("session", "resident", "operation"))
        or any(
            last[k] != state[k] for k in ("protected", "reason", "stop_ns", "zero_ns")
        )
    ):
        raise ValueError("Mismatched terminal result")
    seq: int = state["journal_rows"]
    for line in reversed(lines):
        row: Row = json.loads(line)
        seq -= 1
        if row["seq"] != seq or seq < 0 or row["measurements"]["overflow"]:
            raise ValueError("Incomplete withdrawal")
        for scan in reversed(row["measurements"]["rows"]):
            if scan["kind"] != "uno":
                continue
            if (
                scan["ns"] == state["zero_ns"]
                and scan["firmware_reported"] is True
                and programmed(*scan["snapshot"][9:11]) == scan["pwm"] == 0
                and abs(scan["v"]) <= ZERO
                and len(scan["tap_v"]) == 2
                and all(0 <= v <= ZERO for v in scan["tap_v"])
            ):
                return
            raise ValueError("Invalid final firmware zero")
    raise ValueError("Missing final firmware zero")


def terminal(root: Path, ticket: Row, state: Row) -> None:
    """Persist the owner's actual post-stop scan separately from diagnostics."""
    from oasis_control.cli.resident import durable

    scan: Row = state["zero_scan"]
    cruise.guard(root, ticket["resident"])
    pending: Path = root / "operation.pending"
    reservation: Row = json.loads(pending.read_bytes())
    if pending.is_symlink() or any(
        reservation[k] != ticket[k]
        for k in (
            "session",
            "resident",
            "digest",
            "reserved_s",
            "prepared_ns",
            "supervision",
        )
    ):
        raise ValueError("Changed terminal reservation")
    if (
        any(
            state[k] != ticket[k]
            for k in ("session", "resident", "operation", "digest")
        )
        or state["phase"] != "idle"
        or state["pwm"] != 0
        or state["pending"]
        or not ticket["accepted_ns"] < state["stop_ns"] < state["zero_ns"]
        or state.get("withdrawal_error")
        or scan["kind"] != "uno"
        or scan["ns"] != state["zero_ns"]
        or scan["firmware_reported"] is not True
        or programmed(*scan["snapshot"][9:11]) != 0
        or scan["pwm"] != 0
        or not abs(scan["v"]) <= ZERO
        or len(scan["tap_v"]) != 2
        or not all(0 <= tap <= ZERO for tap in scan["tap_v"])
    ):
        raise ValueError("Mismatched drive withdrawal")
    if ticket.get("drive", {}).get("pulse_ms") or ticket.get("drive", {}).get(
        "station"
    ):
        if (
            state.get("journal_error")
            or state.get("diagnostic_loss")
            or state.get("diagnostic_error")
        ):
            raise ValueError("Local evidence incomplete")
        with (root / str(ticket["session"]) / "owner.jsonl").open("rb") as stream:
            os.fsync(stream.fileno())
    proof: Row = {
        k: state[k]
        for k in (
            "session",
            "resident",
            "operation",
            "digest",
            "phase",
            "pwm",
            "positive_pwm",
            "owner_accepted",
            "stop_ns",
            "zero_ns",
            "reason",
            "protected",
            "zero_scan",
        )
    }
    if ticket.get("drive", {}).get("station"):
        proof["mission"] = state.get("mission")
    if state.get("transition"):
        proof.update(
            {
                k: state.get(k)
                for k in (
                    "transition",
                    "direction",
                    "motion",
                    "rest_mm",
                    "rest_ns",
                    "polarity_ns",
                    "issued_ns",
                    "feasibility",
                    "pulse_timing",
                    "selected_ns",
                    "verified_ns",
                    "powered_ns",
                    "off_ns",
                    "origin_mm",
                    "observed_pwm",
                )
            }
        )
    durable(root / str(ticket["session"]) / "terminal.json", proof, exclusive=True)


def reconcile(root: Path, ticket: Row, state: Row) -> None:
    """Only the resident closing this failed drive can settle its booking."""
    sid: int = ticket["session"]
    owner: Path = root / str(sid)
    pending: Path = root / "operation.pending"
    compact: bool = "owner_accepted" in state
    files: list[str] = [
        "terminal.json" if compact else "owner.jsonl",
        "closure.json",
        "failure.json",
    ]
    cruise.guard(root, ticket["resident"])
    route: Row = cruise.itinerary(root, ticket["operation"])
    if owner.is_symlink() or any(
        p.is_symlink() or not p.is_file()
        for p in [pending, *(owner / f for f in files)]
    ):
        raise ValueError("Missing drive evidence")
    booking: Row = json.loads(pending.read_bytes())
    keys: tuple[str, ...] = (
        "resident",
        "session",
        "digest",
        "reserved_s",
        "prepared_ns" if "prepared_ns" in ticket else "accepted_ns",
        "supervision",
    )
    aux: Row = ticket["aux"]
    if route["drive"].get("ambient"):
        resolved: bool = aux == {"result": "not_requested"}
    else:
        resolved = (
            aux["result"] in ("already_on", "restored_off", "state_changed")
            and aux["exit_code"] == 0
        )
    if (
        ticket["outcome"] != "failed"
        or ticket["operation_outcome"] != "failed"
        or not ticket["withdrawn"]
        or ticket["notes"]
        or ticket["evidence"] != str(owner)
        or ticket["supervision"] != "dualsense"
        or not resolved
        or any(booking[k] != ticket[k] for k in keys)
        or booking["capture"] != str(root)
        or booking["recording"] != "operational"
        or type(booking["reserved_s"]) is not int
        or booking["reserved_s"] != route["seconds"] + 1
        or booking["digest"] != cruise.digest(route)
    ):
        raise ValueError("Unverified interrupted booking")
    closure: Row = json.loads((owner / "closure.json").read_bytes())
    failure: Row = json.loads((owner / "failure.json").read_bytes())
    if (
        closure != {"errors": [], "failure": ticket["failure"]}
        or failure["session"] != sid
        or failure["cleanup"] != []
        or failure["failure"] != ticket["failure"]
        or state["protected"] is not True
        or state.get("journal_error")
        or state.get("withdrawal_error")
        or not 0 < ticket["accepted_ns"] < state["stop_ns"] < state["zero_ns"]
        or any(state[k] != ticket[k] for k in ("session", "resident", "operation"))
        or any(
            state[k] != ticket["owner"][k]
            for k in ("protected", "reason", "stop_ns", "zero_ns")
        )
    ):
        raise ValueError("Unverified protective stop")
    if compact:
        proof: Row = json.loads((owner / "terminal.json").read_bytes())
        if any(
            state[k] != proof[k]
            for k in (
                "session",
                "resident",
                "operation",
                "digest",
                "zero_scan",
                "stop_ns",
                "zero_ns",
                "reason",
                "protected",
            )
        ):
            raise ValueError("Changed terminal evidence")
    else:
        check_journal(owner / "owner.jsonl", route, ticket, state)
    archive(owner, files, interrupted=True)
