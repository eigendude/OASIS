################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Route operator reports while an exclusive zero-output reservation is held."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class Intent:
    """One recognized controller snapshot after emergency-button processing."""

    address: str
    # Confirm level and neutral state of all remaining controls
    confirm: bool
    clear: bool
    # Hardware Unix time, Station reception Unix time and monotonic time in ns
    stamp_ns: int
    wall_ns: int
    now_ns: int

    @property
    def neutral(self) -> bool:
        return self.clear and not self.confirm


class Authorization(Protocol):
    """Optional authorization policy on Station's serialized executor.

    The operator is a controller address. Exclusive gates intercept manual
    input. Authorized time is zero until a new voltage request is permitted.
    Times are Station monotonic and Unix nanoseconds respectively.
    """

    operator: str
    optional_pad: bool
    exclusive: bool
    authorized_ns: int
    running: bool

    def begin(self, session: str, now: int, wall: int, operator: str) -> None: ...
    def evaluate(self, now: int, wall: int, available: bool) -> str: ...
    def report(self, intent: Intent) -> str: ...
    def started(self, now: int, wall: int) -> None: ...
    def end(self, reason: str, now: int, wall: int) -> None: ...
