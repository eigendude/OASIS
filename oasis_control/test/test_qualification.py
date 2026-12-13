################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import pytest

from oasis_control.traction.qualification import MIN_RATE
from oasis_control.traction.qualification import screen


def fixture() -> list[list[str]]:
    result: list[list[str]] = []
    start: int = 0
    for phase, high in [
        ("calibrate", 0),
        ("calibrate", 1),
        ("pre", 0),
        ("isolated", 0),
        ("test", 0),
        ("post", 0),
        ("check", 0),
        ("check", 1),
    ]:
        length: int = 2 * MIN_RATE if phase not in ("test", "calibrate", "check") else 1
        result.append(
            [str(start), str(length), phase] + [str(high)] * 6 + list("11011")
        )
        start += length
    return result


def test_one_sample_and_controls() -> None:
    rows: list[list[str]] = fixture()
    assert screen(rows, MIN_RATE, "latched") == 0
    with pytest.raises(ValueError):
        screen(rows, MIN_RATE, "forward")
    rows[2][3:7] = list("1011")
    assert screen(rows, MIN_RATE, "forward") == 0
    rows[4][3] = "1"
    assert screen(rows, MIN_RATE, "forward") == 1


@pytest.mark.parametrize("field", [0, 1, 5, 6, 7, 8, 9, 10, 11, 12, 13])
def test_no_pass_on_gap_or_single_pulse(field: int) -> None:
    rows: list[list[str]] = fixture()
    rows[4][field] = str(int(not int(rows[4][field])))
    with pytest.raises(ValueError):
        screen(rows, MIN_RATE, "latched")
