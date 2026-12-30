# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Read-only shadow audit of paired 30 A Station feeder indications.

The acquisition owner provides full configuration readbacks on either
side of a scan. Startup metadata alone is insufficient. A result carries
its original observations, including all failures. No motion interface.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from oasis_control.train.feeder_epoch import Board
from oasis_control.train.feeder_epoch import Contract
from oasis_control.train.feeder_epoch import Observation
from oasis_control.train.feeder_epoch import Scale
from oasis_control.train.feeder_epoch import State


def fields(trim: int) -> tuple[int, int, int]:
    """Signed 9-bit QVO, uninterpreted 10-bit SNS and coarse selector."""
    if type(trim) is not int or not 0 <= trim < 2**32:
        raise ValueError("Invalid trim word")
    return ((trim & 511) ^ 256) - 256, (trim >> 9) & 1023, (trim >> 19) & 7


def equivalent(profile: dict[str, Any]) -> dict[str, Any]:
    """Project a historical v1 profile into the Q16 replay domain once."""
    result = profile.copy()
    for key in ("branch_a", "sum_a"):
        if key in result:
            if type(result[key]) is not float or result[key] != 0.350:
                raise ValueError("Expected original Motor 01 v1 0.350 A limit")
            result[key] /= 2
    return result


@dataclass(frozen=True)
class Scan:
    """One original acquisition with a common scan clock and audit sequence.

    Codes are literal 32-bit 0x20, 0x21 and 0x2D words. The board in epoch
    is the pre-read. Preserve the separate post-read even on disagreement.
    All stamps are monotonic ns within one boot.
    """

    epoch: Observation
    word: int
    power_word: int
    fault_word: int
    pre_ns: int
    post_ns: int
    sequence: int
    after: Board


@dataclass(frozen=True)
class Result:
    """A paired indication in A or a latched rejection with no estimate."""

    state: State
    scans: tuple[Scan, Scan]
    amperes: tuple[float, float] | None


class Audit:
    """Validate one immutable pair in one epoch. No fallback or reset."""

    def __init__(self, contract: Contract):
        self.contract = contract
        self._fault: State | None = None
        self._last = 0
        self._sequence = 0

    def _inspect(self, pair: tuple[Scan, Scan], now_ns: int) -> State:
        if self.contract.scale is not Scale.SHADOW:
            return State.VERSION
        if len(pair) != 2:
            return State.INCOMPLETE
        a, b = pair
        state = self.contract.inspect((a.epoch, b.epoch), now_ns)
        if state not in (State.ORIGINAL, State.VOLATILE):
            return state
        if a.epoch.board.boot != b.epoch.board.boot:
            return State.RESET
        if (
            a.sequence != b.sequence
            or a.sequence <= 0
            or (self._sequence and a.sequence != self._sequence + 1)
        ):
            return State.STALE
        for scan in pair:
            board = scan.epoch.board
            if board != scan.after:
                return State.RESET
            if not (
                self._last < scan.epoch.scan_ns
                and 0
                < scan.pre_ns
                <= scan.epoch.scan_ns
                <= scan.epoch.received_ns
                <= scan.post_ns
                <= now_ns
                <= scan.pre_ns + self.contract.age_limit_ns
            ):
                return State.STALE
            if any(
                type(v) is not int or not 0 <= v < 2**32
                for v in (
                    *board.factory,
                    *board.active,
                    scan.word,
                    scan.power_word,
                    scan.fault_word,
                )
            ):
                return State.INCOMPLETE
            if fields(board.active[0])[2] != 4 or any(
                w & (3 << 26) for w in board.factory
            ):
                return State.MISMATCH
            if scan.word >> 31 or scan.fault_word & 6:
                return State.ALARM
        return state

    def observe(self, pair: tuple[Scan, Scan], now_ns: int) -> Result:
        """No signed offset correction of RMS, even under a volatile fit."""
        state = self._fault or self._inspect(pair, now_ns)
        if state not in (State.ORIGINAL, State.VOLATILE):
            self._fault = state
            return Result(state, pair, None)
        a, b = pair
        self._last = a.epoch.scan_ns
        self._sequence = a.sequence

        # 30 A range with the published amplitude factor. Same arithmetic
        # order as the C++ driver. Health and fault must pass independently.
        def current(scan: Scan) -> float:
            return (scan.word >> 16) / 65536.0 * 30.0 * 1.19

        return Result(state, pair, (current(a), current(b)))
