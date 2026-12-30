# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Lossless local sidecar for Station v3 bags, owner journals and playback."""
from __future__ import annotations

import json
import struct
from collections.abc import Iterable
from dataclasses import asdict
from math import isclose
from typing import Any

from oasis_control.measurement.feeder import IRMS
from oasis_control.train.feeder_assessment import SECONDS
from oasis_control.train.feeder_epoch import CommissionedEpoch
from oasis_control.train.feeder_residual import MODEL
from oasis_control.train.feeder_residual import Budget
from oasis_control.train.feeder_residual import Calibration
from oasis_control.train.feeder_residual import Estimate
from oasis_control.train.feeder_residual import Evidence
from oasis_control.train.feeder_residual import OpenWitness
from oasis_control.train.feeder_residual import Residuals
from oasis_control.train.feeder_residual import digest
from oasis_control.train.feeder_trace import Packet
from oasis_drivers.hardware.station_meter import verified_scan


def lease(until_ns: int) -> bytes:
    """One slot, Linux steady-clock expiry. The reader limits it to 250 ms."""
    if type(until_ns) is not int or not 0 < until_ns < 2**63:
        raise ValueError("Invalid expiry")
    return struct.pack("<3Q", 4, 1, until_ns)


def encode(row: dict[str, Any]) -> str:
    """Canonical JSON suitable for JSONL or an offline std_msgs/String bag."""
    return json.dumps(row, sort_keys=True, separators=(",", ":"), allow_nan=False)


def capture(e: Evidence) -> str:
    """Persist before validation so even failed register checks survive."""
    row: dict[str, Any] = asdict(e)
    for p in row["packets"]:
        p["wire"] = p["wire"].hex()
    return encode(
        {"model": MODEL, "evidence": row, "sha256": digest(encode(row).encode())}
    )


def playback(line: str) -> Evidence:
    """Restore *recorded* receipt times. Never use the replay clock as a lease."""
    obj: dict[str, Any] = json.loads(line)
    r: dict[str, Any] = obj["evidence"]
    if obj["model"] != MODEL or obj["sha256"] != digest(encode(r).encode()):
        raise ValueError("Unsupported or corrupt residual tape")
    ep: dict[str, Any] = r["epoch"]
    ep["boards"] = tuple(ep["boards"])
    ep["adapters"] = tuple(ep["adapters"])
    a, b = (Packet(bytes.fromhex(p["wire"]), p["received_ns"]) for p in r["packets"])
    return Evidence(
        CommissionedEpoch(**ep),
        (a, b),
        r["monitor"],
        r["continuous"],
        tuple(r["temperature_k"]),
        tuple(r["supply_v"]),
    )


def metadata(fit: Residuals) -> str:
    """Record once per calibration. Consumers require its exact identity."""
    return encode(
        {"model": MODEL, "identity": fit.identity, "record": asdict(fit.record)}
    )


def comparison(
    e: Evidence,
    result: tuple[Estimate, Estimate],
    record: Calibration,
    owner: dict[str, Any],
    receipt_ns: int,
    decision_ns: int,
) -> str:
    """Join without altering the original controller row or recorded decision.

    receipt_ns and decision_ns are recorded owner monotonic ns. A retrospective
    comparison never claims availability at that decision.
    """
    a, b = e.pair()
    seq: int = a.sample.sequence
    expected: tuple[float | None, ...] = (
        a.sample.volts,
        b.sample.volts,
        a.sample.rms,
        b.sample.rms,
        a.sample.watts,
        b.sample.watts,
    )
    if (
        owner.get("irms") != IRMS
        or owner.get("kind") != "raw"
        or owner.get("quality") not in ("ok", "startup")
        or owner.get("epoch_ns") != e.epoch.reader_ns
        or owner.get("sequence") != seq
        or owner.get("verified_scan") != verified_scan(seq)
        or owner.get("ns") != a.stamp_ns
        or not 0 < receipt_ns <= decision_ns
        or len(owner.get("pub_ns", ())) != 2
        or any(type(n) is not int or n < a.stamp_ns for n in owner["pub_ns"])
        or tuple(v.sample for v in result) != (a.sample, b.sample)
        or record.witness.epoch != e.epoch
        or record.available_ns >= a.scan_ns
        or record.identity != result[0].calibration
        or result[0].calibration != result[1].calibration
        or not owner.get("values")
        or len(owner["values"]) < 6
        or any(
            x is None or not isclose(x, y, rel_tol=1e-12, abs_tol=1e-12)
            for x, y in zip(expected, owner["values"][:6], strict=True)
        )
    ):
        raise ValueError("Incompatible owner evidence")
    return encode(
        {
            "model": MODEL,
            "authority": False,
            "owner": owner,
            "receipt_ns": receipt_ns,
            "decision_ns": decision_ns,
            "source": digest(capture(e).encode()),
            "estimates": [asdict(v) for v in result],
            "filter_sequences": [
                list(range(seq - t.count + 1, seq + 1)) for t in (a, b)
            ],
        }
    )


def reconstruct(
    lines: Iterable[str],
    expected: str,
    witness: OpenWitness,
    budget: Budget,
    pending: Iterable[str] = (),
) -> Residuals:
    """Recompute from raw evidence with an external witness and budget.

    No deserialization of trusted estimates. Reject mismatched or missing
    members, even on the same installation. Preserve the original inputs.
    """
    obj: dict[str, Any] = json.loads(expected)
    record: dict[str, Any] = obj["record"]
    if obj["model"] != MODEL:
        raise ValueError("Wrong calibration revision")
    rows: list[Evidence] = []
    for line in lines:
        if len(rows) >= SECONDS * 30:
            raise ValueError("Excess calibration support")
        rows.append(playback(line))
    fit: Residuals = Residuals(
        tuple(rows),
        witness,
        record["fits"][0]["start_ns"],
        record["available_ns"],
        budget,
        map(playback, pending),
    )
    if metadata(fit) != encode(obj):
        raise ValueError("Changed calibration or support")
    return fit
