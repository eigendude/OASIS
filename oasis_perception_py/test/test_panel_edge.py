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


def test_partial_exit_with_reflecting_end_face() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 3, np.uint8)
    # A dim near-side corner and a separate reflective end face share
    # the same stripe. A moving corner must still be followed immediately.
    for x in (60, 60, 80, 60):
        frame.fill(3)
        frame[285:400, :x, 1:] = 32
        frame[330:350, :x] = 0
        for level in (0, 28, 50, 0):
            frame[303:328, x + 7 : x + 15, 1:] = level
            assert locate(frame, 60) in (x - 1, x)


def test_lower_stripe_needs_area_and_corner_support() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 4, np.uint8)
    frame[285:400, :111, 1:] = 24
    frame[339:361, :111, 1:] = 9
    frame[343, :111, 1:] = 3
    # Keep the lower part dim. One noisy line lacks sufficient contrast.
    frame[361:400, :111, 1:] = 12
    assert locate(frame, 114) is None
    frame[342:345, :111, 1:] = 3
    assert locate(frame, 114) in (110, 111)
    frame[:303] = 4
    assert locate(frame, 114) is None
    frame[:, :] = 4
    assert locate(frame, 114) is None


def test_flying_launch_rejects_a_handle_with_stripe_on_both_sides() -> None:
    frame = np.full((480, 640, 3), 5, np.uint8)
    frame[285:400, :550, 1:] = 48
    frame[330:350, :550] = 0
    frame[292:318, 410:440, 1:] = 85
    assert locate(frame, 440) in (439, 440)
    assert locate(frame, 440, verify_end=True) is None
    assert locate(frame, 540, verify_end=True) in (549, 550)


def test_full_search_skips_a_handle_on_the_left_panel() -> None:
    frame: np.ndarray = np.full((480, 640, 3), 5, np.uint8)
    frame[275:390, 140:488, 1:] = 40
    frame[330:350, 140:488] = 0
    frame[292:318, 160:191, 1:] = 130
    assert locate(frame, 320, radius=320, verify_end=True) in (487, 488)
    assert locate(frame, 190, verify_end=True) is None


def test_wall_wire_beyond_a_true_panel_end() -> None:
    frame = np.zeros((480, 640, 3), np.uint8)
    frame[285:400, :359] = 40
    frame[330:350, :359] = 0
    frame[312:330, 373:392] = 30
    frame[355:370, 373:392] = 30
    assert locate(frame, 373, verify_end=True) in (358, 359)
