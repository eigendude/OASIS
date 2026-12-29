# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Factory pair, volatile identity, interruption and mixed-clock fixtures."""
from dataclasses import replace

from oasis_control.train.feeder_epoch import Board
from oasis_control.train.feeder_epoch import Contract
from oasis_control.train.feeder_epoch import Observation
from oasis_control.train.feeder_epoch import ReplayLatch
from oasis_control.train.feeder_epoch import Scale
from oasis_control.train.feeder_epoch import State


S = (0x23E01F, 33423360, 573440, 532480, 33538559)
F = (0x245015, 0, 573440, 532480, 33538559)
STATION = Board("label-1", 1, S, S, "boot", "sensor1", True, 0)
FAR = Board("label-6", 6, F, F, "boot", "sensor6", True, 0)
TRIAL = replace(STATION, active=(0x23E020, *S[1:]), writes=1)
ORIGINAL = Contract((STATION, FAR), "A", Scale.LEGACY, 10)
TRIM = Contract((TRIAL, FAR), "B", Scale.SHADOW, 10)


def sample(b: Board) -> Observation:
    return Observation(b, "B", Scale.SHADOW, 0, 100, 103, True, False)


def test_configs() -> None:
    a, b = sample(TRIAL), sample(FAR)
    assert TRIM.inspect((a, b), 110) == State.VOLATILE
    old = tuple(
        replace(sample(v), calibration="A", scale=Scale.LEGACY) for v in (STATION, FAR)
    )
    assert ORIGINAL.inspect(old, 109) == State.ORIGINAL
    assert TRIM.inspect((b, a), 109) == State.REPLACED
    assert TRIM.inspect((a,), 109) == State.INCOMPLETE
    for board, state in [
        (STATION, State.RESET),
        (replace(TRIAL, boot="new"), State.RESET),
        (replace(TRIAL, generation="other"), State.RESET),
        (replace(TRIAL, active=()), State.INCOMPLETE),
        (replace(TRIAL, active=(0x23E021, *S[1:])), State.MISMATCH),
        (replace(TRIAL, active=(*TRIAL.active[:-1], 0)), State.MISMATCH),
        (replace(TRIAL, identity="same words, replacement"), State.REPLACED),
        (replace(TRIAL, factory=F), State.REPLACED),
        (replace(TRIAL, locked=False), State.ACCESS),
        (replace(TRIAL, writes=2), State.REPEATED),
        (replace(TRIAL, writes=0), State.MISMATCH),
    ]:
        assert TRIM.inspect((sample(board), b), 109) == state


def test_report_and_reset() -> None:
    a, b = sample(TRIAL), sample(FAR)
    for r, state in [
        (replace(a, calibration=""), State.INCOMPLETE),
        (replace(a, calibration="A"), State.VERSION),
        (replace(a, scale=Scale.LEGACY), State.VERSION),
        (replace(a, corrections=1), State.REPEATED),
        (replace(a, valid=False), State.ALARM),
        (replace(a, alarm=True), State.ALARM),
        (replace(a, received_ns=112), State.STALE),
        (replace(a, scan_ns=101), State.STALE),
    ]:
        assert TRIM.inspect((r, b), 105) == state
    assert TRIM.inspect((a, b), 111) == State.STALE
    for active in (False, True):
        latch = ReplayLatch(TRIM)
        assert latch.observe((sample(STATION), b), 105, active=active) == State.RESET
        assert latch.observe((a, b), 106, active=active) == (
            State.RESET if active else State.VOLATILE
        )
