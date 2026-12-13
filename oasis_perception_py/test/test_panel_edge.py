################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import numpy as np
from oasis_perception.motion.edge import locate


def test_crop_and_contrast() -> None:
    frame: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    assert locate(frame, 100) is None
    frame[285:400, :61, 1:] = 60
    assert locate(frame, 100) is None
    frame[330:350, :61] = 0
    assert locate(frame, 100) in (60, 61)
    assert locate(frame, 5) is None
    assert locate(frame, 250) is None
    frame[:, :53] = 0
    assert locate(frame, 30) is None
