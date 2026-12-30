# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Physical mux, IPR and locked words 0x0B..0x0F by Station feeder index."""

# One exact expected EEPROM and active bank per installation. A persistent
# trim change needs a reviewed replacement here after locked cold readback.
# This is also the build input for native Station evidence validation.
BANKS: tuple[tuple[int, ...], ...] = (
    (1, 30, 0x0023E021, 0x01FE0000, 0x0008C000, 0x00082000, 0x01FFC1FF),
    (6, 30, 0x00245015, 0, 0x0008C000, 0x00082000, 0x01FFC1FF),
)


def verified_scan(sequence: int) -> int:
    """Last full sweep closed by a lock read. Zero means startup only."""
    return 0 if sequence < 12 else sequence - (sequence - 1) % 11
