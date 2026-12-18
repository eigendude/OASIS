################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Route alignment must abstain when electrical continuity is lost."""

import pytest

from oasis_control.train.fingerprint import Alignment
from oasis_control.train.fingerprint import Scan
from oasis_control.train.fingerprint import template


def samples() -> list[Scan]:
    return [Scan(i / 10, 0.15 - i / 2500, 0.09 + i / 2500, 2.3) for i in range(201)]


def test_halfway() -> None:
    data = samples()
    tracker = Alignment(template(data, 20))
    for point in data[:100]:
        result = tracker.update(point)
        assert result and 0 < result.lo <= result.mid <= result.hi <= 1
    assert result is not None
    assert 0.40 < result.mid < 0.60
    assert tracker.update(data[99]) is None
    assert tracker.update(data[100]) is None


@pytest.mark.parametrize(
    "bad",
    [
        Scan(0.1, 0.12, 0.05, 2.31),
        Scan(0.1, 0.2, 0.1, float("nan")),
        Scan(0.1, 0.1, 0.31, 2.0),
        Scan(0.1, 0.14, 0.10, 0),
    ],
)
def test_abstain(bad: Scan) -> None:
    data = samples()
    tracker = Alignment(template(data, 20))
    assert tracker.update(data[0])
    assert bad.share is None
    assert tracker.update(bad) is None
    assert tracker.update(data[2]) is None
    data[1] = bad
    with pytest.raises(ValueError):
        template(data, 20)


def test_missing_pairs() -> None:
    data = samples()
    tracker = Alignment(template(data, 20))
    assert tracker.update(data[0])
    assert tracker.update(data[2]) is None
    with pytest.raises(ValueError):
        template(data[2:], 20)
