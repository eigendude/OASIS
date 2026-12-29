# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Paired open evidence, loss of access lock and counterfactual bounds."""
from dataclasses import replace
from math import sqrt

import pytest

from oasis_control.train.feeder_epoch import Board
from oasis_control.train.feeder_epoch import Contract
from oasis_control.train.feeder_epoch import Observation
from oasis_control.train.feeder_epoch import Scale
from oasis_control.train.feeder_epoch import State
from oasis_control.train.feeder_shadow import translated
from oasis_control.train.feeder_zero import ZeroEvidence
from oasis_control.train.feeder_zero import rms_range
from oasis_control.train.reachability import Interval


S: tuple[int, ...] = (0x23E01F, 33423360, 573440, 532480, 33538559)
F: tuple[int, ...] = (0x245015, 0, 573440, 532480, 33538559)
TRIAL: Board = Board("label-1", 1, S, (0x23E021, *S[1:]), "boot", "s1", True, 1)
FAR: Board = Board("label-6", 6, F, F, "boot", "s6", True, 0)
PAIR: Contract = Contract((TRIAL, FAR), "cal", Scale.SHADOW, 10)
LIMIT: int = 120_000_000
ZERO: ZeroEvidence = ZeroEvidence(
    "witness",
    PAIR,
    (1, LIMIT + 1),
    LIMIT,
    LIMIT + 2,
    True,
    True,
    (Interval(-0.02, 0), Interval(0, 0.01)),
)
NOW: int = LIMIT + 6


def sample(board: Board) -> Observation:
    return Observation(board, "cal", Scale.SHADOW, 0, NOW - 2, NOW - 1, True, False)


def test_bind_open() -> None:
    obs: tuple[Observation, ...] = (sample(TRIAL), sample(FAR))
    assert ZERO.inspect(obs, NOW) == State.VOLATILE
    for bad in (
        replace(ZERO, source=""),
        replace(ZERO, accepted=False),
        replace(ZERO, open_confirmed=False),
        replace(ZERO, scans_ns=(1,)),
        replace(ZERO, gap_limit_ns=0),
    ):
        assert bad.inspect(obs, NOW) == State.INCOMPLETE
    for other in (
        replace(ZERO, available_ns=NOW - 2),
        replace(ZERO, available_ns=LIMIT),
        replace(ZERO, scans_ns=(1, 1)),
        replace(ZERO, scans_ns=(2, 1)),
        replace(ZERO, scans_ns=(1, LIMIT + 2)),
    ):
        assert other.inspect(obs, NOW) == State.STALE
    later: int = NOW + 100_000_000
    gap: ZeroEvidence = replace(ZERO, scans_ns=(1, 133_347_461), available_ns=later - 3)
    assert (
        gap.inspect(
            tuple(replace(o, scan_ns=later - 2, received_ns=later - 1) for o in obs),
            later,
        )
        == State.STALE
    )
    assert ZERO.inspect(obs[:1], NOW) == State.INCOMPLETE
    for board, state in (
        (replace(TRIAL, active=S, writes=0), State.RESET),
        (replace(TRIAL, boot="new"), State.RESET),
        (replace(TRIAL, locked=False), State.ACCESS),
        (replace(TRIAL, identity="swap"), State.REPLACED),
        (replace(TRIAL, writes=2), State.REPEATED),
        (replace(TRIAL, active=(0x23E020, *S[1:])), State.MISMATCH),
    ):
        assert ZERO.inspect((sample(board), obs[1]), NOW) == state
    assert (
        ZERO.inspect((obs[0], sample(replace(FAR, generation="s7"))), NOW)
        == State.RESET
    )
    assert (
        ZERO.inspect((replace(obs[0], calibration="old"), obs[1]), NOW) == State.VERSION
    )
    assert ZERO.inspect((replace(obs[0], corrections=1), obs[1]), NOW) == State.REPEATED


def test_translation() -> None:
    for rms in (0.0, 0.01, 0.175, 0.35):
        for d in (-0.05, 0.0, 0.07):
            assert rms_range(rms, Interval(d, d)) == translated(rms, d)
    assert rms_range(0.125, Interval(-0.2, -0.1)) == Interval(0, 0.325)
    assert rms_range(0.125, Interval(-0.25, 0.25), mean_a=Interval(0, 0)) == Interval(
        0.125, sqrt(5) / 8
    )
    assert rms_range(
        0.125, Interval(-0.25, 0), mean_a=Interval(0.125, 0.125)
    ) == Interval(0, 0.125)
    with pytest.raises(ValueError):
        rms_range(0.1, Interval(0, 0), mean_a=Interval(0, 0.2))
    for invalid in (-1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            rms_range(invalid, Interval(0, 0))
