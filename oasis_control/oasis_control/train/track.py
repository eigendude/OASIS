################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Nominal centerline millimeters from J00, positive in forward travel."""

from itertools import accumulate
from math import pi


# J00 starts the long straight. J78 closes at J00. S1 to S4 are the
# joints after pieces 40, 52, 56 and 68. Preserve the unadjusted R40 arcs
PIECES = "S" * 30 + "L" * 10 + "RR" + "S" * 8 + "RRLLLLRR" + "S" * 8 + "RR" + "L" * 10
JOINTS = tuple(
    accumulate((128.0 if k == "S" else 40 * pi for k in PIECES), initial=0.0)
)
LENGTH = JOINTS[-1]


def chainage(print_center: float, rear: float) -> float:
    """The print-to-J00 survey is independent of camera registration."""
    return (print_center - rear) % LENGTH


def travel(circuits: int, departure: float, arrival: float) -> float:
    """Unwrapped distance between two Station poses, including parking error."""
    return circuits * LENGTH + (departure - arrival)
