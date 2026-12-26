# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Liveness of the mapped emergency input, independent of button activity."""

from __future__ import annotations

from dataclasses import dataclass

from oasis_control.measurement.support import Row


# Bound age from both the actual source and Station callback entry
FRESH_NS: int = 200_000_000


@dataclass
class Channel:
    """Source stamps are Unix ns. Receipt and expiry are monotonic seconds."""

    session: int
    address: str
    source: bytes
    scan: bytes
    connections: tuple[str, ...]
    stamp_ns: int
    receipt: float
    deadline: float

    def alive(self, now: float, wall: int) -> bool:
        return (
            self.receipt <= now < self.deadline and 0 <= wall - self.stamp_ns < FRESH_NS
        )

    def advance(self, now: float, wall: int, stamp: int) -> bool:
        # An expired path cannot repair itself with a later queued report
        if (
            not self.alive(now, wall)
            or not 0 < stamp - self.stamp_ns < FRESH_NS
            or not 0 <= wall - stamp < FRESH_NS
        ):
            return False
        self.stamp_ns, self.receipt = stamp, now
        self.deadline = now + (FRESH_NS - (wall - stamp)) / 1e9
        return True

    def status(self) -> Row:
        return {
            "session": self.session,
            "address": self.address,
            "input_gid": self.source.hex(),
            "scan_gid": self.scan.hex(),
            "connections": self.connections,
            "source_ns": self.stamp_ns,
            "receipt": self.receipt,
            "deadline": self.deadline,
        }
