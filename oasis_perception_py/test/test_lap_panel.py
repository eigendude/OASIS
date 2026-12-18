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


def test_shadowed_rail_requires_a_continuous_foot() -> None:
    # The upper part of the rail disappeared under the cycling LEDs.
    for x in (582, 516, 481, 375):
        frame: np.ndarray = np.full((480, 640, 3), 3, np.uint8)
        for row in range(399, 426):
            col: int = x + round((row - 394) * (x - 320) / 600)
            frame[row, col - 7 : col + 8, 1:] = (12, 22)
        found: int | None = front(frame)
        assert found is not None and abs(found - x) <= 3
        frame[410:415] = 3
        assert front(frame) is None


def test_bright_short_reflection_does_not_replace_full_rail() -> None:
    frame: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    for row in range(360, 432):
        for x, level in ((460, 35), (550, 80 if 398 < row < 427 else 0)):
            col: int = x + round((row - 394) * (x - 320) / 600)
            frame[row, col - 7 : col + 8, 1:] = level
    found: int | None = front(frame)
    assert found is not None and abs(found - 460) <= 4


def test_side_handoff_flow() -> None:
    from oasis_perception.motion.flying import translation

    rng: np.random.Generator = np.random.default_rng(9)
    before: np.ndarray = rng.integers(0, 200, (140, 275), dtype=np.uint8)
    after: np.ndarray = np.roll(before, -13, axis=1)
    dx, n = translation(before, after)
    assert dx is not None and abs(dx + 13) < 1 and n >= 5
    blank: np.ndarray = np.zeros_like(before)
    assert translation(blank, blank)[0] is None


def test_rail_step_needs_distributed_matching_texture() -> None:
    from oasis_perception.motion.flying import rail_translation

    rng: np.random.Generator = np.random.default_rng(15)
    a: np.ndarray = rng.integers(0, 220, (140, 275), dtype=np.uint8)
    b: np.ndarray = np.roll(a, -19, axis=1)
    assert rail_translation(a, b, -18) == (-19.0, 16)
    assert rail_translation(a, b, -9)[0] is None
    assert rail_translation(a, b, 19)[0] is None
    assert rail_translation(a, a, -18)[0] is None
    assert rail_translation(a, np.zeros_like(a), -18)[0] is None
    b[:, 110:] = a[:, 110:]
    assert rail_translation(a, b, -19)[0] is None


def test_reversible_side_motion_requires_distributed_forward_matches() -> None:
    from oasis_perception.motion.flying import side_translation

    rng = np.random.default_rng(102)
    a = rng.integers(0, 190, (214, 364), dtype=np.uint8)
    for dy in (-4, 0, 3):
        b = np.roll(a, (dy, -22), axis=(0, 1))
        assert side_translation(a, b) == (-22.0, 30)
        assert side_translation(b, a)[0] is None
    assert side_translation(a, a)[0] is None
    assert side_translation(a, np.roll(a, (8, -22), axis=(0, 1)))[0] is None
    b = a.copy()
    b[:80] = np.roll(a[:80], -22, axis=1)
    assert side_translation(a, b)[0] is None
    b[80:] = 0
    assert side_translation(a, b)[0] is None
    assert side_translation(a, np.zeros_like(a))[0] is None


def test_extended_pose_needs_two_real_lower_corners() -> None:
    from oasis_perception.motion.flying import lower_corners

    frame = np.zeros((480, 640, 3), np.uint8)
    valid = np.full((480, 640), 220, dtype=np.float32)
    frame[361:373, 280:584] = 40
    assert lower_corners(frame, (valid, valid), 603)
    valid[:, 584:] = 0
    assert not lower_corners(frame, (valid, valid), 603)
    valid[:] = 220
    frame[361:373, :280] = 40
    assert not lower_corners(frame, (valid, valid), 603)


def test_narrow_rail_requires_recent_motion_and_image_support() -> None:
    from oasis_perception.motion.flying import narrow_step

    image = np.full((480, 640, 3), 3, np.uint8)
    image[355:430, 318:323, 1:] = 25
    assert front(image) is None
    assert narrow_step(image, 341, -21, 19) == 320
    assert narrow_step(image, None, -21, 19) is None
    assert narrow_step(image, 341, -21, 4) is None
    assert narrow_step(image, 341, -10, 19) is None
    assert narrow_step(image, 320, 0, 19) is None
    assert narrow_step(image, 305, 15, 19) is None
    assert narrow_step(np.zeros_like(image), 341, -21, 19) is None


def test_rear_guard_requires_shape_and_side() -> None:
    from oasis_perception.motion.flying import rear_tip

    scene: np.ndarray = np.zeros((480, 640, 3), np.uint8)
    assert rear_tip(scene) is None
    for row in range(346, 412):
        x: int = round(50 + (404 - row) * 0.42)
        scene[row, x - 4 : x + 5, :] = 90
    assert rear_tip(scene) is None
    scene[290:356, :29] = 50
    x_tip: int | None = rear_tip(scene)
    assert x_tip is not None and abs(x_tip - 50) <= 2
    scene[350:390, 35:] = 0
    assert rear_tip(scene) is None


def test_dim_panel_needs_both_faces_and_stripe() -> None:
    from oasis_perception.motion.edge import locate

    for x in (96, 160, 240, 295):
        frame = np.zeros((480, 640, 3), np.uint8)
        frame[:, :, 0] = 65
        frame[275:317, :x, 2] = 14
        assert locate(frame, x + 20, verify_end=True) is None
        frame[349:380, :x, 2] = 9
        edge = locate(frame, x + 20, verify_end=True)
        assert edge is not None and abs(edge - x) <= 2
        frame[317:349, :x, 2] = 12
        assert locate(frame, x + 20, verify_end=True) is None


def test_platform_body_requires_two_consistent_edges() -> None:
    from oasis_perception.motion.lap import body_support

    image = np.zeros((480, 640, 3), np.uint8)
    image[275:295, 426:, 2] = 30
    assert not body_support(image, 371)
    image[296:317, 424:, 2] = 30
    assert body_support(image, 371)
    assert not body_support(image, 405)
    assert not body_support(image, 360)


def test_bridge_pitch_requires_consistent_pairs_above_the_stripe() -> None:
    from oasis_perception.motion.flying import lower_corners

    frame = np.zeros((480, 640, 3), np.uint8)
    valid = np.full((480, 640), 220, dtype=np.float32)
    frame[348:358, 248:551] = 40
    assert not lower_corners(frame, (valid, valid), 563)
    frame[358:366, 250:550] = 14
    assert lower_corners(frame, (valid, valid), 563)
    valid[355, 550:] = 0
    assert not lower_corners(frame, (valid, valid), 563)
    valid[:] = 220
    frame[358:366, 225:250] = 14
    assert not lower_corners(frame, (valid, valid), 563)
