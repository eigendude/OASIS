# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Pair one Station picture to its own calibration, in either callback order."""

from __future__ import annotations

from typing import Any

from oasis_control.measurement.support import Row
from oasis_drivers.telemetrix.motor_window import writer_id


class ExposurePair:
    """No most-recent substitution. Loss retires this pair until explicitly reset."""

    def __init__(self) -> None:
        self.pending: dict[str, tuple[int, int, Any, Row]] = {}
        self.writers: dict[str, bytes] = {}
        self.last: tuple[int, int] = (0, 0)
        self.retired: bool = False

    def push(self, kind: str, message: Any, meta: Row) -> None:
        stamp: int = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        seq: Any = meta.get("publication_sequence_number")
        writer: bytes = writer_id(meta.get("publisher_gid"))
        if (
            self.retired
            or kind not in ("video", "info")
            or type(seq) is not int
            or seq <= 0
            or not message.header.frame_id
            or not 0 <= message.header.stamp.nanosec < 10**9
            or not writer
            or writer != self.writers.setdefault(kind, writer)
            or kind in self.pending
            or stamp <= self.last[0]
            or (self.last[1] and seq != self.last[1] + 1)
        ):
            self.retired = True
            raise ValueError("Station callback continuity or publisher")
        self.pending[kind] = stamp, seq, message, meta

    def take(self) -> tuple[Any, Row, int] | None:
        if self.retired:
            raise ValueError("Station pair retired")
        if len(self.pending) < 2:
            return None
        stamp, seq, video, metadata = self.pending["video"]
        ns, number, info, _ = self.pending["info"]
        if (stamp, seq, video.header.frame_id) != (ns, number, info.header.frame_id):
            self.retired = True
            raise ValueError("Mixed Station exposure")
        self.last = stamp, seq
        self.pending.clear()
        return video, metadata, ns
