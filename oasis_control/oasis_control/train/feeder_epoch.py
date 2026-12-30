# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline calibration-state audit. No authorization or hardware interface."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from oasis_control.measurement.feeder import IRMS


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
    scale: str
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
    scale: str
    age_limit_ns: int

    def inspect(self, observations: tuple[Observation, ...], now_ns: int) -> State:
        """Compare both feeders in one epoch, with no fallback conversion."""
        if (
            not self.calibration
            or len(observations) != 2
            or len(self.boards) != 2
            or self.age_limit_ns <= 0
            or self.scale != IRMS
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
            if obs.calibration != self.calibration or obs.scale != self.scale:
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


@dataclass(frozen=True)
class CommissionedEpoch:
    """Physical evidence for *both* boards, separate from configuration.

    Identities and adapter numbers are in mux 1,6 order. Power and owner
    identify uninterrupted witness intervals. Unknown continuity always
    ends the epoch, even on a matching readback. Reader is V3 system ns.
    """

    boot: str
    reader_ns: int
    power: str
    owner: str
    boards: tuple[str, str]
    adapters: tuple[int, int]
    installation: str

    def check(self) -> None:
        """Only the single locked installation is eligible."""
        if (
            not all(
                type(v) is str and v.strip()
                for v in (self.boot, self.owner, self.power, *self.boards)
            )
            or type(self.reader_ns) is not int
            or self.reader_ns <= 0
            or len(self.boards) != 2
            or not all(self.boards)
            or len(set(self.boards)) != 2
            or len(self.adapters) != 2
            or len(set(self.adapters)) != 2
            or any(type(v) is not int or v < 0 for v in self.adapters)
            or self.installation != COMMISSIONED
        ):
            raise ValueError("Unknown commissioned epoch")


# SHA-256 of the two sorted, indented locked register maps, no newline
COMMISSIONED: str = "7d07b711f95852883079e84f1fcd44ea26583029f8981d6bc927d7b61a781be8"
