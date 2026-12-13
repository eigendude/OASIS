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

    def expire(self, now: float) -> bool:
        if self.owner and now >= self.deadline:
            self.owner = ""
            return True
        return False

    def accept(
        self, address: str, neutral: bool, now: float, deadline: float, interlock: bool
    ) -> bool:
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
