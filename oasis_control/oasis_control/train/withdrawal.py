# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Read a closed journal outside the owner, lease and booking paths."""

from __future__ import annotations

import json
from pathlib import Path
from statistics import fmean

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train.protection import ElectricalWindow


# Bound read cost independent of drive time. At ordinary rates 2 MiB
# includes several one-second windows on both sides of the decision.
TAIL: int = 2 * 1024 * 1024


def summarize(rows: list[Row], scans: list[Row]) -> str:
    if not rows:
        return "no pairs"
    first: int = rows[0]["ns"]
    last: int = rows[-1]["ns"]
    rail: list[float] = [r["v"] for r in scans if first <= r["ns"] <= last]
    means: list[float] = [fmean(r["values"][i] for r in rows) for i in range(6)]
    a, b, p, q = means[2:]
    return (
        f"{len(rows)} {'pair' if len(rows) == 1 else 'pairs'} {first}–{last} ns · Station/Far "
        f"{a * 1000:.3f}/{b * 1000:.3f} mA · sum {(a + b) * 1000:.3f} mA · "
        f"{p:+.3f}/{q:+.3f} W · sum {p + q:+.3f} W"
        + (f" · rail {fmean(rail):.3f} V" if rail else " · rail unknown")
    )


def describe(path: Path, ticket: Row) -> list[str]:
    owner: Row = ticket["owner"]
    cut: int = owner["stop_ns"]
    with path.open("rb") as f:
        header: Row = json.loads(f.readline(TAIL))
        begin: int = f.tell()
        if f.seek(0, 2) - begin > TAIL:
            f.seek(-TAIL, 2)
            f.readline(TAIL)
        else:
            f.seek(begin)
        tail: bytes = f.read(TAIL)
    batches: list[Row] = [json.loads(line) for line in tail.splitlines()]
    last: Row = batches[-1]["result"]
    if (
        not tail.endswith(b"\n")
        or last["phase"] != "idle"
        or any(
            ticket[k] != last[k] or ticket[k] != header["request"][k]
            for k in ("resident", "session")
        )
        or header["request"]["digest"] != ticket["digest"]
        or last.get("digest", ticket["digest"]) != ticket["digest"]
        or any(owner[k] != last[k] for k in ("stop_ns", "reason", "zero_ns"))
        or owner.get("diagnostic_loss")
        or owner.get("journal_error")
        or any(
            r["seq"] != i
            or r["measurements"].get("irms") != IRMS
            or r["measurements"]["overflow"]
            for i, r in enumerate(batches, batches[0]["seq"])
        )
    ):
        raise ValueError("Incomplete or conflicting owner record")
    policy: Row = header["plan"]["request"]["policy"]
    n: int = policy["current_pairs"]
    raw: list[Row] = []
    scans: list[Row] = []
    filtered: list[Row] = []
    inputs: list[Row] = []
    since: int = 0
    decision: int = 0
    for batch in batches:
        event: Row = batch.get("event") or {}
        if event.get("requested") and event.get("leg") == "depart" and not since:
            since = event["decision_ns"]
        # A withdrawal consumes the preceding replies. The batch at
        # withdrawal can contain another pair not yet seen by the client.
        if event.get("withdraw") == owner["reason"]:
            decision = event["decision_ns"]
            inputs = [v for v in raw if since < v["ns"] <= decision]
        for sample in batch["measurements"]["rows"]:
            if sample["kind"] in ("raw", "filtered") and sample.get("irms") != IRMS:
                raise ValueError("Incompatible IRMS journal row")
            if sample["kind"] == "raw":
                if raw and sample["ns"] <= raw[-1]["ns"]:
                    raise ValueError("Invalid pair order")
                raw.append(sample)
            if sample["kind"] == "filtered":
                filtered.append(sample)
            if sample["kind"] == "uno":
                scans.append(sample)
    before: list[Row] = [v for v in raw if v["ns"] <= cut]
    after: list[Row] = [v for v in raw if v["ns"] > cut]
    lines: list[str] = []
    if owner["reason"].startswith("Feeder ") and "study stop" in owner["reason"]:
        # Match the actual branch and channel in the recorded owner error
        from oasis_control.train.protection import check_branch

        _, channel, kind, *_rest = owner["reason"].split()
        index: int = int(channel)
        for pair in (raw if kind == "raw" else filtered):
            if pair["ns"] > cut:
                break
            values: list[float] = pair["values"]
            try:
                check_branch(
                    index + (4 if kind == "raw" else 0),
                    (values[index], values[index + 2], values[index + 4], True),
                    header["plan"]["request"]["stops"],
                )
            except ValueError as exc:
                if str(exc) == owner["reason"]:
                    lines.append(f"Trigger · {kind} · " + summarize([pair], scans))
                    break
        if not lines:
            lines.append("Trigger pair unverified")
    if owner["reason"] in ("Sustained current", "Sustained signed power"):
        guard: ElectricalWindow = ElectricalWindow(policy)
        # Ignore a partial history at the beginning of a truncated tail
        context: int = int(policy["power_s"] * 1e9)
        for i, v in enumerate(inputs):
            try:
                guard.observe(v["ns"], v["values"])
            except ValueError as error:
                if batches[0]["seq"] and v["ns"] - inputs[0]["ns"] < context:
                    continue
                if str(error) != owner["reason"]:
                    break
                size: int = n if str(error) == "Sustained current" else len(guard.power)
                window: list[Row] = inputs[i + 1 - size : i + 1]
                lines.append(
                    f"Trigger · {summarize(window, scans)} · "
                    f"decision +{(decision - v['ns']) / 1e6:.1f} ms · cut +{(cut - v['ns']) / 1e6:.1f} ms"
                )
                if i >= size and str(error) == "Sustained current":
                    previous: float = fmean(
                        sum(r["values"][2:4]) for r in inputs[i - size : i]
                    )
                    lines.append(f"Previous {size} pairs · {previous * 1000:.3f} mA")
                break
        if not lines:
            lines.append("Trigger window unverified")
    lines.append("Before cut · " + summarize(before[-n:], scans))
    lines.append("After cut · " + summarize(after[:n], scans))
    return lines


def failure_lines(root: Path, ticket: Row) -> list[str]:
    """Optional output. Never amend the ticket or infer successful withdrawal."""
    if not ticket.get("closed_ns") or not (
        ticket.get("outcome") == "failed"
        or (ticket.get("owner") or {}).get("protected")
    ):
        return []
    try:
        return describe(root / str(int(ticket["session"])) / "owner.jsonl", ticket)
    except Exception:
        return ["Electrical context unavailable · check the original journal"]
