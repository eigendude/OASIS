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


def test_end_reflection_under_changing_light() -> None:
    frame: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    frame[285:400, :290, 1:] = 40
    frame[330:350, :290] = 0
    for level in (0, 30, 60, 100, 0):
        frame[313:326, 288:296, 1:] = level
        assert locate(frame, 290) in (289, 290)


def test_bright_highlight_inside_side_panel() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 6, np.uint8)
    frame[285:400, :412, 1:] = 40
    frame[330:350, :412] = 0
    frame[300:317, 360:376, 1:] = 82
    assert locate(frame, 412) in (411, 412)


def test_narrow_handle_and_dim_end() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 16, np.uint8)
    frame[285:400, :408, 1:] = 42
    frame[330:350, :408] = 0
    # A narrow specular highlight beats the true edge on a single row
    frame[302:312, 360:372, 1:] = 84
    assert locate(frame, 413) in (407, 408)
