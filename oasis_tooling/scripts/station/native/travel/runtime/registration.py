# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Adapter to a pinned Station registration provider. No fit or adoption."""

from __future__ import annotations

import json
from dataclasses import asdict
from typing import Any


def _pin(row: Row) -> bytes:
    return json.dumps(row, sort_keys=True, allow_nan=False).encode()


Row = dict[str, Any]


def bound(basis: Row, e: Row, proof: Row) -> bool:
    """Match the two independent optical paths to this exact native record."""
    pair: Row = proof["pair"]
    if not (
        pair["valid"] is True
        and pair["publisher"] == basis["writer"]
        and pair["sequence"] == e["publisher_sequence"]
        and pair["lock"] == basis["track"]
        and pair["placement_id"] == basis["placement_id"]
        and list(pair["registrations"])
        == [basis[k] for k in ("parent", "stripe", "camera")]
        and pair["source_ns"] == e["header_ns"]
        and pair["sensor_ns"] == e["sensor_ns"]
        and e["generation"] == basis["generation"]
        and e["header_ns"] > basis["last_ns"]
    ):
        return False
    path: str
    for path in ("native", "decoded"):
        p: Row = proof[path]
        if not (
            p["valid"] is True
            and not p["reason"]
            and p["revision"] == basis["track"]
            and p["source_ns"] == e["header_ns"]
            and p["generation"] == e["generation"]
            and p["wall"]["valid"] is True
            and p["mask"]["known"] is True
            and not p["missing"]
            and not p["exceed"]
        ):
            return False
    return True


class Monitor:
    """One immutable held registration with exact-exposure monitor callbacks.

    Call with 2L.16's Monitor and Pair constructed from the same verified
    base, reference, placement and candidate. A new pose needs a new
    instance after independent approval. No persistent pose updates here.
    """

    def __init__(self, basis: Row, owner: Any, pair: Any) -> None:
        self.pin: bytes = _pin(basis)
        self.owner: Any = owner
        self.pair: Any = pair
        self.last: int = basis["last_ns"]
        self.retired: bool = False

    def check(
        self,
        basis: Row,
        exposure: Row,
        panel: Row,
        luma: Any,
        color: Any,
        observed: Row,
        decoded: Row,
    ) -> Row:
        if self.retired:
            raise ValueError("retired Station registration")
        # Exceptions and incomplete checks cannot leave the old lock valid
        self.retired = True
        stamp: int = exposure["header_ns"]
        s: Row = observed["observations"]["native"]["stripe"]
        if not (
            _pin(basis) == self.pin
            and type(stamp) is int
            and stamp > self.last
            and stamp == observed["ns"] == s["ns"]
            and exposure["sequence"] == s["native_sequence"]
            and exposure["publisher_sequence"] == s["sequence"]
            and exposure["sensor_ns"] == s["sensor_ns"]
            and exposure["generation"] == s["generation"] == basis["generation"]
            and panel["reason"] == 3
            and panel["stripes"] == 1
            and s["status"] == "direct"
            and s["publisher"] == basis["writer"]
            and s["calibration"] == basis["parent"]
            and s["survey"] == basis["survey"]
            and s["camera_calibration"] == basis["camera"]
            and s["registration"] == basis["stripe"]
            and s["camera_frame"] == basis["frame"]
            and panel["u_px"] == s["u_px"]
            and panel["v_px"] == s["v_px"]
        ):
            raise ValueError("unmatched native exposure")
        self.last = stamp
        result: Row = asdict(
            self.owner.check(stamp, exposure["generation"], luma, color)
        )
        proofs: Row = {"native": result, "decoded": decoded}
        proofs["pair"] = self.pair.read(observed, proofs)
        self.retired = not bound(basis, exposure, proofs)
        return proofs
