################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Human-assisted start policy for Station's existing visibility stream."""

from __future__ import annotations


# Require at least three consecutive hidden frames spanning 100 ms. At the
# recorded 15 Hz this normally takes three frames. No position is inferred.
MIN_FRAMES: int = 3
STABLE_NS: int = 100_000_000
# Bound both publication age and observation gaps to 250 ms
FRESH_NS: int = 250_000_000

PROMPTS: dict[str, str] = {
    "positioning": "Place or drive the boxcar over the checkerboard, then release all controls.",
    "ready": "LEGO AI is READY. Press and release A to confirm.",
    "pressed": "Release A with all traction controls neutral.",
    "confirmed": "Confirmed. Keep controls neutral while waiting for a fresh command.",
}


class Placement:
    """Identify uninterrupted board states from fresh, distinct publications."""

    def __init__(self) -> None:
        self.faults: int = 0
        self.last_fault: str = ""
        self.reset()

    def reset(self) -> None:
        self._source: int = 0
        self._writer: bytes = b""
        self._deadline: int = 0
        self._visible: bool = False
        self._first: int = 0
        self._count: int = 0

    def fresh(self, now_ns: int) -> bool:
        return now_ns < self._deadline

    def observe(
        self, visible: bool, source_ns: int, writer: bytes, now_ns: int, wall_ns: int
    ) -> None:
        age: int = wall_ns - source_ns
        valid: bool = source_ns > self._source and any(writer) and 0 <= age < FRESH_NS
        if (
            not valid
            or (self._writer and self._writer != writer)
            or (self._deadline and not self.fresh(now_ns))
        ):
            self.faults += 1
            if age < 0:
                self.last_fault = "placement_future"
            elif age >= FRESH_NS or (self._deadline and not self.fresh(now_ns)):
                self.last_fault = "placement_stream_timeout"
            elif not any(writer) or (self._writer and self._writer != writer):
                self.last_fault = "placement_writer"
            else:
                self.last_fault = "placement_out_of_order"
            self._count = self._deadline = 0
        if not valid:
            return
        self._source = source_ns
        self._writer = writer
        self._deadline = now_ns + FRESH_NS - age
        if not self._count or visible != self._visible:
            self._first = source_ns
            self._visible = visible
            self._count = 0
        self._count += 1

    def evidence(self, now_ns: int, *, visible: bool = False) -> int:
        if (
            self.fresh(now_ns)
            and self._visible == visible
            and self._count >= MIN_FRAMES
            and self._source - self._first >= STABLE_NS
        ):
            return self._first
        return 0


def obsolete_exposure(stamp: object, latest: int, wall: int) -> bool:
    """Drop superseded or expired pixels. Never advance a clock on receipt.

    The caller checks the writer and handles malformed/future observations.
    All channels from one exposure share its original age.
    """
    return (
        type(stamp) is int
        and 0 < stamp <= wall
        and (stamp <= latest or wall - stamp >= FRESH_NS)
    )
