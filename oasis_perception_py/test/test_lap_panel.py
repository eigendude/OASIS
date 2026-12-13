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


def test_approach_contrast_and_crop() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 4, np.uint8)
    frame[230:310, 390:445] = 255
    frame[300:405, 375:381] = 130
    assert front(frame) is None
    for level in (22, 60, 110):
        for x in (545, 510, 432, 298):
            sample: np.ndarray = frame.copy()
            sample[303:400, x:, 1:] = level
            sample[331:347, x:] = 1
            edge: int | None = front(sample)
            assert edge is not None and abs(x - edge) <= 2
    frame[302:400, :241] = 80
    frame[333:342, :241] = 0
    assert front(frame) is None
    frame[303:400, 480:] = 100
    assert front(frame) is None
