################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Arbitrate manual control without knowledge of any gamepad mapping."""

from __future__ import annotations


class ManualAuthority:
    """One active address with a monotonic deadline in seconds."""

    def __init__(self) -> None:
        self.owner: str = ""
        self.at_neutral: bool = False
        self.deadline: float = 0.0
        self.neutral: dict[str, float] = {}
        self.reason: str = "no_input"
        self._idle_since: int | None = None
        self._idle_until: int = 0

    def interrupt_idle(self) -> None:
        """Discard partial dwell, including interruptions between ticks."""
        self._idle_since = None

    def release_idle(self, now_ns: int, feedback_until_ns: int, dwell_ns: int) -> None:
        """Yield on continuous fresh neutral and verified idle output only."""
        until: int = min(int(self.deadline * 1e9), feedback_until_ns)
        if not self.owner or not self.at_neutral or now_ns >= until:
            self.interrupt_idle()
            return
        if self._idle_since is None or now_ns >= self._idle_until:
            self._idle_since = now_ns
        self._idle_until = until
        if now_ns - self._idle_since < dwell_ns:
            return

        # Preserve just this pad's last neutral report, with its original
        # expiry. A deliberate input can reclaim control on the very next
        # report. This is neither a disconnect nor a watchdog timeout.
        self.neutral.clear()
        self.neutral[self.owner] = self.deadline
        self.owner = ""
        self.deadline = 0.0
        self.at_neutral = False
        self.reason = "neutral"
        self.interrupt_idle()

    def expire(self, now: float) -> bool:
        if self.owner and now >= self.deadline:
            self.interrupt_idle()
            self.owner = ""
            return True
        return False

    def accept(
        self, address: str, neutral: bool, now: float, deadline: float, interlock: bool
    ) -> bool:
        if not neutral:
            self.interrupt_idle()
        if self.owner and self.owner != address:
            self.reason = "other_controller"
            return False
        if not self.owner:
            if neutral:
                self.neutral[address] = deadline
                self.reason = "neutral"
                return False
            if now >= self.neutral.pop(address, 0.0):
                self.reason = "neutral_required"
                return False
            self.owner = address
            self.deadline = deadline
            self.neutral.clear()
        elif interlock and not neutral:
            self.reason = "neutral_required"
            return False
        self.at_neutral = neutral
        self.reason = "accepted"
        return True
