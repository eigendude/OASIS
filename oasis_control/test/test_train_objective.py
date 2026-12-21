################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import pytest

from oasis_control.train import track


def test_forward_chainage() -> None:
    assert len(track.PIECES) == 78 and track.PIECES.count("S") == 46
    assert [track.JOINTS[n] for n in (0, 1, 30, 40, 52, 56, 68, 78)] == pytest.approx(
        [0, 128, 3840, 5096.637061, 6623.291886, 7125.946711, 8652.601535, 9909.238597],
        abs=0.000001,
        rel=0,
    )
    assert track.chainage(0, 40) == track.LENGTH - 40
    assert track.chainage(track.LENGTH, 0) == 0
    assert track.travel(1, 50, 51) == track.LENGTH - 1
