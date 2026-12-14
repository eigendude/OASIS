################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Right-hand arrivals cannot be inferred from the departing rear edge."""

import numpy as np
from oasis_perception.motion.lap import front


def test_rail_and_wall_cable() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 7, np.uint8)
    frame[290:420, 362:367] = 60
    assert front(frame) is None
    for x in (585, 541, 440, 318):
        for level in (30, 72):
            a = frame.copy()
            for i in range(360, 432):
                j = x + round((i - 394) * (x - 320) / 600)
                a[i, j - 6 : j + 7, 1:] = level
            found = front(a)
            assert found is not None and abs(found - x) <= 4


def test_approach_with_reflection_on_body() -> None:
    # The weaker body reflection in B01 was about 90 px behind the rail.
    frame: np.ndarray = np.full((480, 640, 3), 7, np.uint8)
    for x, level in ((496, 48), (585, 22)):
        for row in range(360, 432):
            col: int = x + round((row - 394) * (x - 320) / 600)
            frame[row, col - 6 : col + 7, 1:] = level
    found: int | None = front(frame)
    assert found is not None and abs(found - 496) <= 4
