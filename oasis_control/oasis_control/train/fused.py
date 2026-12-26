# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Small, exact-query join for the existing fused posterior and its support."""

from __future__ import annotations

import math

from oasis_control.measurement.support import Row
from oasis_control.train.departure import Direct
from oasis_control.train.regulation import supported


class Fusion:
    """Retain eight queries per stream, including loss and conflicting copies."""

    def __init__(self) -> None:
        self.direct: Direct = Direct()
        self.pending: list[Row] = []
        self.dropped: int = 0
        self.parts: dict[int, Row] = {}
        self.latest: Row = {}
        self.conflict: bool = False
        self.losses: list[int] = [0, 0]
        self.sequence: list[int] = [0, 0]

    def receive(
        self,
        kind: str,
        ns: int,
        values: Row,
        receipt: int,
        seq: int,
        pub: int = 0,
        dds: int = 0,
    ) -> None:
        if len(self.pending) >= 16:
            self.dropped += 1
        else:
            self.pending.append(
                {
                    "stream": kind,
                    "ns": ns,
                    "sequence": seq,
                    "callback_ns": receipt,
                    "publication_ns": pub,
                    "receipt_ns": dds,
                    "data": values,
                }
            )
        i: int = int(kind == "track")
        if seq > 0:
            if self.sequence[i]:
                self.losses[i] += max(0, seq - self.sequence[i] - 1)
            self.sequence[i] = max(seq, self.sequence[i])
        if ns <= 0 or ns > receipt:
            self.conflict = True
            return
        pair: Row = self.parts.setdefault(ns, {})
        if len(self.parts) > 8:
            del self.parts[min(self.parts)]
        if pair.setdefault(kind, values) != values:
            self.conflict = True
        pair.setdefault(kind + "_dds", [pub, dds])
        pair.setdefault(kind + "_receipt_ns", receipt)
        pair.setdefault(kind + "_sequence", seq)
        if self.latest.get("ns", 0) >= ns:
            return
        if pair.get("status", {}).get("state") == "lost":
            self.latest = dict(ns=ns, lost=True, **pair)
            return
        if not ("track" in pair and "status" in pair):
            return
        track: Row = pair["track"]
        status: Row = pair["status"]
        if track["cameras"] != status["mask"]:
            self.conflict = True
            return
        joined: Row = dict(
            ns=ns,
            **track,
            **status,
            track_receipt_ns=pair["track_receipt_ns"],
            status_receipt_ns=pair["status_receipt_ns"],
            status_dds=pair["status_dds"],
            track_dds=pair["track_dds"],
            sequences=[pair["status_sequence"], pair["track_sequence"]],
            losses=self.losses.copy(),
        )
        try:
            supported(joined, receipt)
        except ValueError:
            self.conflict = True
            return
        self.latest = joined

    def estimate(
        self,
        ns: int,
        frame: str,
        s: float,
        v: float,
        covariance: list[float],
        mask: int,
        receipt: int,
        seq: int,
        pub: int = 0,
        dds: int = 0,
    ) -> None:
        if (
            frame != "track"
            or len(covariance) != 4
            or not all(map(math.isfinite, [s, v, *covariance]))
        ):
            self.conflict = True
            return
        self.receive(
            "track",
            ns,
            {
                "position_m": s,
                "velocity_mps": v,
                "covariance": covariance,
                "cameras": mask,
            },
            receipt,
            seq,
            pub,
            dds,
        )

    def status(
        self, message: str, receipt: int, seq: int, pub: int = 0, dds: int = 0
    ) -> None:
        try:
            ns, state, seen, mask = message.split()
            self.receive(
                "status",
                int(ns),
                {"state": state, "observed_ns": int(seen), "mask": int(mask)},
                receipt,
                seq,
                pub,
                dds,
            )
        except ValueError:
            self.conflict = True

    def drain(self) -> Row:
        batch: Row = {"updates": self.pending, "dropped": self.dropped}
        self.pending = []
        self.dropped = 0
        return batch

    def snapshot(self) -> Row:
        return {"conflict": True} if self.conflict else self.latest
