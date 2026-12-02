################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Track button presses independently for each connected controller."""


class ButtonEdges:
    def __init__(self) -> None:
        self._held: set[str] = set()

    def pressed(self, address: str, down: bool) -> bool:
        """Report a down edge immediately, including the first input report."""
        if not down:
            self._held.discard(address)
            return False
        if address in self._held:
            return False
        self._held.add(address)
        return True

    def keep_connected(self, addresses: set[str]) -> None:
        self._held.intersection_update(addresses)
