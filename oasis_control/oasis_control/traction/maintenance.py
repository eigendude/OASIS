################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Connected maintenance transaction for a controller outside Station.

No concrete power transport is installed. The independent device must keep
isolation on timeout, loss of this process or any reset. A release returns to
unarmed idle only. This module has no command to energize or clear E-stop.
"""

from __future__ import annotations

import re
import secrets
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Protocol


class Work(Enum):
    """Each change needs independent electrical qualification."""

    CONTROL = "conductor_restart"
    DRIVERS = "bridge_restart"
    DEPLOY = "oasis_deploy"
    RESET = "uno_reset"
    FLASH = "firmware_upload"
    REBOOT = "station_reboot"
    DRIVER = "driver_restart"
    SUPERVISOR = "supervisor_restart"
    RESUME = "campaign_resume"


class Blocked(RuntimeError):
    """No release or retry is permitted with this transaction."""


@dataclass(frozen=True)
class Change:
    """Bind a request to one installation and the exact version transition."""

    work: Work
    # SHA-256 IDs for as-built hardware and before/after software manifests
    assembly: str
    before: str
    after: str

    def __post_init__(self) -> None:
        """Reject unrecognized operations and incomplete version identities."""
        if not isinstance(self.work, Work) or not all(
            isinstance(s, str) and re.fullmatch("[a-f0-9]{64}", s)
            for s in (self.assembly, self.before, self.after)
        ):
            raise ValueError("Unknown operation or build identity")


# Deliberately empty. An offline trace screen alone cannot add a release.
QUALIFIED: frozenset[Change] = frozenset()


@dataclass(frozen=True)
class Proof:
    """Independent readback, acquired AFTER the device receives the challenge."""

    # One-use challenge, transaction ID and hardware manifest digest
    challenge: str
    transaction: str
    assembly: str
    # Power controller boot identity and strictly increasing sample sequence
    boot: str
    sequence: int
    # Hardware-maintained mode. Idle is still electrically disarmed
    maintenance: bool
    # Positive indications, each from a separate feedback circuit
    first_open: bool
    second_open: bool
    gated_low: bool
    bridge_quiet: bool
    station_quiet: bool
    far_quiet: bool
    # Health includes continuity, watchdog, self-test and pulse catcher
    healthy: bool
    fault: bool
    estop: bool


@dataclass(frozen=True)
class Station:
    """Trusted observation of the running installation after discovery."""

    # Receipt on the coordinating host's monotonic clock in ns
    observed: int
    # Installed version digest, Station boot ID and current command epoch
    manifest: str
    boot: str
    epoch: str
    # Exactly one conductor, bridge owns Uno, feedback and inputs fresh
    healthy: bool
    # Zero duty/request, forward initialization verified, no permit or owner
    passive: bool
    # Fresh neutral inputs with no latent mode or held control
    neutral: bool
    estop: bool


class Action(Enum):
    """The only operations offered by the maintenance transport."""

    HOLD = "inhibit"
    CHECK = "readback"
    IDLE = "release_to_disarmed_idle"


class Plant(Protocol):
    """Hardware adapter on a host that survives a Station reboot.

    Exchange must use an authenticated channel. HOLD is persistent, exclusive
    and invalidates any prior arm. IDLE is conditional on the same current
    isolation and cannot close contacts. Start and poll must be nonblocking.
    A failed connection never implies successful maintenance.
    """

    def exchange(self, action: Action, transaction: str, challenge: str) -> Proof: ...
    def inspect(self) -> Station | None: ...
    def quiesce(self, transaction: str) -> None: ...
    def start(self, change: Change, transaction: str) -> None: ...
    def finished(self, transaction: str) -> bool: ...
    def verified(self, change: Change, transaction: str) -> bool: ...


# Provisional host checks. These do not set the independent hardware timeout.
# Require fresh independent measurements at gaps shorter than 100 ms.
GAP_NS: int = 100_000_000
# One continuous second of positive isolation before maintenance
ISOLATION_NS: int = 1_000_000_000
# Two seconds of fresh passive Station state after restoration
RESTORE_NS: int = 2_000_000_000
# Bound the entire operation, including reboots, to ten minutes
BUDGET_NS: int = 600_000_000_000


@dataclass(frozen=True)
class Receipt:
    """An audit result only. No motor or campaign authorization is returned."""

    transaction: str
    work: Work
    readings: int
    estop: bool
    idle: bool


class Maintenance:
    """One serialized transaction with positive isolation through restoration."""

    def __init__(
        self, plant: Plant, clock: Callable[[], int], wait: Callable[[], None]
    ) -> None:
        self._plant: Plant = plant
        self._clock: Callable[[], int] = clock
        self._wait: Callable[[], None] = wait
        self._transaction: str = secrets.token_hex(16)
        self._boot: str = ""
        self._sequence: int = 0
        self._last: int | None = None
        self._deadline: int = 0
        self._estop: bool = False
        self._readings: int = 0

    def _time(self) -> int:
        now: int = self._clock()
        if now >= self._deadline or (
            self._last is not None and not 0 <= now - self._last < GAP_NS
        ):
            raise Blocked("Observation gap or deadline")
        return now

    def _check(self, change: Change, action: Action) -> int:
        start: int = self._time()
        nonce: str = secrets.token_hex(16)
        p: Proof = self._plant.exchange(action, self._transaction, nonce)
        now: int = self._time()
        if (
            not 0 <= now - start < GAP_NS
            or p.challenge != nonce
            or p.transaction != self._transaction
            or p.assembly != change.assembly
            or not p.boot
            or (self._boot and self._boot != p.boot)
            or not isinstance(p.sequence, int)
            or isinstance(p.sequence, bool)
            or p.sequence <= self._sequence
            or p.maintenance is not (action != Action.IDLE)
            or not all(
                v is True
                for v in (
                    p.first_open,
                    p.second_open,
                    p.gated_low,
                    p.bridge_quiet,
                    p.station_quiet,
                    p.far_quiet,
                    p.healthy,
                )
            )
            or p.fault is not False
            or not isinstance(p.estop, bool)
            or (action is Action.IDLE and p.estop)
            or (self._estop and not p.estop)
        ):
            raise Blocked("Independent isolation evidence rejected")
        self._boot = p.boot
        self._sequence = p.sequence
        self._last = now
        self._estop |= p.estop
        self._readings += 1
        return now

    def run(self, change: Change) -> Receipt:
        if self._deadline:
            raise Blocked("Spent transaction")
        if change not in QUALIFIED:
            raise Blocked("No qualified connected path for this assembly and build")
        self._deadline = self._clock() + BUDGET_NS
        try:
            return self._execute(change)
        except BaseException:
            # Never release in a finally block. A lost ACK is ambiguous.
            try:
                self._plant.exchange(
                    Action.HOLD, self._transaction, secrets.token_hex(16)
                )
            except Exception:
                pass
            raise

    def _settled(self, change: Change, initial: Station | None) -> Station:
        span: int = ISOLATION_NS if initial is None else RESTORE_NS
        since: int | None = None
        previous: Station | None = None
        boundary: int = self._time()
        while True:
            self._wait()
            self._check(change, Action.CHECK)
            s: Station | None = self._plant.inspect()
            received: int = self._time()
            if s is None:
                since = None
                continue
            if s.observed > received:
                raise Blocked("Future Station timestamp")
            if s.observed < boundary or received - s.observed >= GAP_NS:
                since = None
                continue
            if s.estop is True:
                self._estop = True
            if (
                s.manifest != (change.before if initial is None else change.after)
                or not s.boot
                or not s.epoch
                or s.healthy is not True
                or s.passive is not True
                or s.neutral is not True
                or s.estop is not self._estop
                or (previous and (s.boot != previous.boot or s.epoch != previous.epoch))
            ):
                raise Blocked("Station is not verified passive")
            if previous and s.observed <= previous.observed:
                if s.observed < previous.observed:
                    raise Blocked("Station observation out of order")
                continue
            if initial:
                if change.work is Work.REBOOT and s.boot == initial.boot:
                    raise Blocked("Reboot not observed")
                if s.epoch == initial.epoch:
                    raise Blocked("Previous command epoch still valid")
            if (
                since is None
                or previous is None
                or s.observed - previous.observed >= GAP_NS
            ):
                since = s.observed
            previous = s
            if s.observed - since >= span:
                return s

    def _execute(self, change: Change) -> Receipt:
        plant: Plant = self._plant
        self._check(change, Action.HOLD)
        plant.quiesce(self._transaction)
        initial: Station = self._settled(change, None)
        self._check(change, Action.CHECK)
        plant.start(change, self._transaction)
        while True:
            done: bool = plant.finished(self._transaction)
            if done is True:
                break
            if done is not False:
                raise Blocked("Unknown job state")
            self._wait()
            self._check(change, Action.CHECK)
        self._check(change, Action.CHECK)
        if plant.verified(change, self._transaction) is not True:
            raise Blocked("Maintenance result not verified")
        self._settled(change, initial)
        self._check(change, Action.CHECK)
        if not self._estop:
            self._check(change, Action.IDLE)
        return Receipt(
            self._transaction, change.work, self._readings, self._estop, not self._estop
        )
