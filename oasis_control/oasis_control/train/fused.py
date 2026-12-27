# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Small, exact-query join for the existing fused posterior and its support."""

from __future__ import annotations

import math

from oasis_control.measurement.support import Row
from oasis_control.train.departure import Direct
from oasis_control.train.regulation import LOSS
from oasis_control.train.regulation import QUERY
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
        self.last_conflict: Row = {}
        self.check_ns: int = 0
        self.writers: tuple[str, str] = ("", "")
        self.losses: list[int] = [0, 0]
        self.sequence: list[int] = [0, 0]

    def reject(self, reason: str, receipt: int, **details: object) -> None:
        """Keep the fault through withdrawal and discard both sides of the join."""
        self.conflict = True
        self.last_conflict = dict(reason=reason, callback_ns=receipt, **details)
        self.check_ns = 0
        self.parts.clear()
        self.latest = {}

    def recheck(self, now: int, writers: tuple[str, str], idle: bool) -> None:
        """Only an idle owner can requalify a conflicting reader."""
        if not self.conflict:
            return
        # Fast DDS encodes the 12-byte participant prefix in the first
        # 24 hex digits. Match both distinct writers to current discovery.
        if (
            not idle
            or not all(writers)
            or writers[0] == writers[1]
            or writers[0][:24] != writers[1][:24]
            or self.latest.get("ns", 0) > now
            or not supported(self.latest, now)
            or self.latest["writers"] != writers
            or self.latest["observed_ns"] <= self.last_conflict["callback_ns"]
        ):
            self.check_ns = 0
            return
        if not self.check_ns or self.writers != writers:
            self.check_ns = now
            self.writers = writers
            return
        # Span the entire support-loss horizon between two graph checks.
        # Reused exposure times and one good packet cannot end a fault.
        if now - self.check_ns >= LOSS and self.latest["observed_ns"] > self.check_ns:
            self.conflict = False
            self.last_conflict = {**self.last_conflict, "recovered_ns": now}
            self.check_ns = 0

    def receive(
        self,
        kind: str,
        ns: int,
        values: Row,
        receipt: int,
        seq: int,
        pub: int = 0,
        dds: int = 0,
        writer: bytes = b"",
    ) -> None:
        metadata: Row = {
            "stream": kind,
            "ns": ns,
            "sequence": seq,
            "publication_ns": pub,
            "receipt_ns": dds,
            "writer": writer.hex(),
        }
        if len(self.pending) >= 16:
            self.dropped += 1
        else:
            self.pending.append({**metadata, "callback_ns": receipt, "data": values})
        i: int = int(kind == "track")
        if seq > 0:
            if self.sequence[i]:
                self.losses[i] += max(0, seq - self.sequence[i] - 1)
            self.sequence[i] = max(seq, self.sequence[i])
        if ns <= 0 or ns > receipt:
            self.reject(f"Invalid {kind} query time", receipt, **metadata)
            return
        pair: Row = self.parts.setdefault(ns, {})
        if len(self.parts) > 8:
            del self.parts[min(self.parts)]
        if pair.setdefault(kind, values) != values:
            self.reject(f"Different copies of {kind}", receipt, **metadata)
            return
        if self.check_ns and metadata["writer"] != self.writers[i]:
            self.check_ns = 0
        pair.setdefault(kind + "_writer", metadata["writer"])
        pair.setdefault(kind + "_dds", [pub, dds])
        pair.setdefault(kind + "_receipt_ns", receipt)
        pair.setdefault(kind + "_sequence", seq)
        if self.latest.get("ns", 0) >= ns:
            return
        if pair.get("status", {}).get("state") == "lost":
            self.check_ns = 0
            self.latest = dict(ns=ns, lost=True, **pair)
            return
        if not ("track" in pair and "status" in pair):
            return
        track: Row = pair["track"]
        status: Row = pair["status"]
        if track["cameras"] != status["mask"]:
            self.reject(
                "Track and status masks disagree",
                receipt,
                track_mask=track["cameras"],
                status_mask=status["mask"],
                **metadata,
            )
            return
        joined: Row = dict(
            ns=ns,
            **track,
            **status,
            track_receipt_ns=pair["track_receipt_ns"],
            status_receipt_ns=pair["status_receipt_ns"],
            status_dds=pair["status_dds"],
            track_dds=pair["track_dds"],
            writers=(pair["status_writer"], pair["track_writer"]),
            sequences=[pair["status_sequence"], pair["track_sequence"]],
            losses=self.losses.copy(),
        )
        try:
            usable: bool = supported(joined, receipt)
        except ValueError as error:
            self.reject(str(error), receipt, **metadata)
            return
        if self.check_ns and (
            not usable
            or joined["writers"] != self.writers
            or ns - self.latest["ns"] > QUERY
        ):
            self.check_ns = 0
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
        writer: bytes = b"",
    ) -> None:
        if (
            frame != "track"
            or len(covariance) != 4
            or not all(map(math.isfinite, [s, v, *covariance]))
        ):
            self.reject(
                "Invalid track message",
                receipt,
                ns=ns,
                sequence=seq,
                writer=writer.hex(),
            )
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
            writer,
        )

    def status(
        self,
        message: str,
        receipt: int,
        seq: int,
        pub: int = 0,
        dds: int = 0,
        writer: bytes = b"",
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
                writer,
            )
        except ValueError:
            self.reject(
                "Invalid optical status", receipt, sequence=seq, writer=writer.hex()
            )

    def drain(self) -> Row:
        batch: Row = {"updates": self.pending, "dropped": self.dropped}
        self.pending = []
        self.dropped = 0
        return batch

    def snapshot(self) -> Row:
        if self.conflict:
            return {"conflict": True, "last_conflict": self.last_conflict}
        return self.latest
