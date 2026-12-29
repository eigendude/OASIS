# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline calibration-state audit. No authorization or hardware interface."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class Scale(Enum):
    LEGACY = "legacy-sQ15"
    SHADOW = "ACS37800-IRMS-uQ16-shadow/1"


class State(Enum):
    INCOMPLETE = "missing identity or incomplete readback"
    REPLACED = "identity mismatch"
    RESET = "reset or lost volatile trim"
    MISMATCH = "configuration mismatch"
    ACCESS = "customer access not locked"
    REPEATED = "duplicate calibration"
    VERSION = "mixed calibration or indication revision"
    STALE = "unavailable or stale observation"
    ALARM = "invalid observation or alarm"
    ORIGINAL = "original configuration observed"
    VOLATILE = "volatile configuration observed"


@dataclass(frozen=True)
class Board:
    """A verified inventory binding is separate from the nonunique words."""

    identity: str
    mux: int
    factory: tuple[int, ...]
    active: tuple[int, ...]
    boot: str
    generation: str
    locked: bool
    writes: int


@dataclass(frozen=True)
class Observation:
    """Clocks share a witnessed monotonic domain. Age starts at the scan."""

    board: Board
    calibration: str
    scale: Scale
    corrections: int
    scan_ns: int
    received_ns: int
    valid: bool
    alarm: bool


@dataclass(frozen=True)
class Contract:
    """An immutable expected pair supplied by the offline reviewer."""

    boards: tuple[Board, Board]
    calibration: str
    scale: Scale
    age_limit_ns: int

    def inspect(self, observations: tuple[Observation, ...], now_ns: int) -> State:
        """Compare both feeders in one epoch, with no fallback conversion."""
        if (
            not self.calibration
            or len(observations) != 2
            or len(self.boards) != 2
            or self.age_limit_ns <= 0
            or not isinstance(self.scale, Scale)
        ):
            return State.INCOMPLETE
        if self.boards[0].identity == self.boards[1].identity:
            return State.REPLACED
        for index, (obs, target) in enumerate(
            zip(observations, self.boards, strict=True)
        ):
            board = obs.board
            if (
                any(
                    not v.identity
                    or not v.boot
                    or not v.generation
                    or len(v.factory) != 5
                    or len(v.active) != 5
                    for v in (target, board)
                )
                or not obs.calibration
            ):
                return State.INCOMPLETE
            if (
                target.mux != (1, 6)[index]
                or board.mux != target.mux
                or board.identity != target.identity
                or board.factory != target.factory
            ):
                return State.REPLACED
            if board.boot != target.boot or board.generation != target.generation:
                return State.RESET
            if not board.locked or not target.locked:
                return State.ACCESS
            if board.writes > 1 or obs.corrections != 0:
                return State.REPEATED
            changed = target.active != target.factory
            if changed and (
                index != 0
                or target.factory[1:] != target.active[1:]
                or target.factory[0] >> 9 != target.active[0] >> 9
            ):
                return State.MISMATCH
            if changed and board.active == board.factory:
                return State.RESET
            if (
                board.active != target.active
                or board.writes != target.writes
                or target.writes != int(changed)
            ):
                return State.MISMATCH
            if obs.calibration != self.calibration or obs.scale is not self.scale:
                return State.VERSION
            if obs.alarm or not obs.valid:
                return State.ALARM
            if (
                not 0
                < obs.scan_ns
                <= obs.received_ns
                <= now_ns
                <= obs.scan_ns + self.age_limit_ns
            ):
                return State.STALE
        if observations[0].scan_ns != observations[1].scan_ns:
            return State.STALE
        if self.boards[0].factory != self.boards[0].active:
            return State.VOLATILE
        return State.ORIGINAL


@dataclass
class ReplayLatch:
    """Do not clear an interrupted operation on a later matching report."""

    contract: Contract
    interruption: State | None = None

    def observe(
        self, observations: tuple[Observation, ...], now_ns: int, *, active: bool
    ) -> State:
        """An interrupted record remains interrupted until the replay ends."""
        if self.interruption is not None:
            return self.interruption
        state = self.contract.inspect(observations, now_ns)
        if active and state not in (State.ORIGINAL, State.VOLATILE):
            self.interruption = state
        return state
