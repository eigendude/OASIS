################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay real D5 snapshots and vary one property at a time."""

from __future__ import annotations

from dataclasses import replace

import pytest

from oasis_control.train.programmed import Batch
from oasis_control.train.programmed import RailJoin
from oasis_control.train.programmed import programmed


RAW = (
    1797725189,
    321571,
    1797725189,
    329441,
    977567156,
    1260,
    2924,
    10,
    240,
    19246,
    9006,
    0,
    0,
    0,
    1160,
    1449,
    132,
    159,
    1156,
)
STAMP = 1797725189321571000
ADC = Batch(1.94674, None, 0, 1449 / 10230)


def test_configuration() -> None:
    assert programmed(814, 814) == 0
    assert programmed(0x132E, 814) == 0
    assert programmed(0x632E, 814) == 255
    assert programmed(0x732E, 814) == -255
    assert programmed(19246, 9006) == 46
    assert programmed(0x5B2E, 9006) == -46
    for state, timer in [
        (0xB2E, 9006),
        (19246, 9007),
        (19246, 814),
        (19246, 0x332E),
        (0x432E, 814),
        (0x232E, 814),
        (0x4BFF, 0x23FF),
        (0x4B00, 0x2300),
    ]:
        with pytest.raises(ValueError):
            programmed(state, timer)


def test_exact_join() -> None:
    j = RailJoin()
    assert j.analog(STAMP - 1000, ADC) is None
    assert j.snapshot(RAW) is None
    r = j.analog(STAMP, ADC)
    assert r and r.count is None and r.volts == ADC.volts and r.programmed == 46
    assert j.snapshot(RAW) is j.analog(STAMP, ADC) is None
    assert j.snapshot((RAW[0], RAW[1] - 1, *RAW[2:])) and j.latest is r
    with pytest.raises(ValueError):
        j.analog(STAMP, replace(ADC, volts=0))
    with pytest.raises(ValueError):
        j.snapshot((*RAW[:9], 814, 814, *RAW[11:]))
    for i in range(1, 19):
        assert j.analog(STAMP + i * 40000000, ADC) is None
    assert j.last == STAMP and j.missed > 0
    assert j.snapshot(RAW) is None


def test_eviction_preserves_missing_side_and_origin() -> None:
    join: RailJoin = RailJoin()
    join.analog(STAMP - 1000, ADC)
    join.snapshot(RAW)
    for index in range(1, 17):
        stamp: int = STAMP + index * 1000
        join.analog(stamp, ADC)
        assert join.snapshot((RAW[0], RAW[1] + index, *RAW[2:]))
        if index == 15:
            assert join.missed == join.missing_timer == 1
            assert join.last_missing_ns == STAMP - 1000
    assert join.missed == 2 and join.missing_adc == 1
    assert join.last_missing_ns == STAMP
    assert join.last == STAMP + 16000


def test_bad_batch() -> None:
    for n, value in [(5, 1000), (6, 2200), (7, 9), (14, 850), (15, 1450), (17, 1023)]:
        j = RailJoin()
        j.analog(STAMP, ADC)
        with pytest.raises(ValueError):
            j.snapshot((*RAW[:n], value, *RAW[n + 1 :]))
