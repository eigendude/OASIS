# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Calibration observations and protection equivalence, without devices."""

from dataclasses import replace

import pytest

from oasis_control.train.feeder_epoch import Board
from oasis_control.train.feeder_epoch import Contract
from oasis_control.train.feeder_epoch import Observation
from oasis_control.train.feeder_epoch import Scale
from oasis_control.train.feeder_epoch import State
from oasis_control.train.feeder_indication import Audit
from oasis_control.train.feeder_indication import Scan
from oasis_control.train.feeder_indication import equivalent
from oasis_control.train.feeder_indication import fields


def sample(b: Board) -> Scan:
    o = Observation(b, "original", Scale.SHADOW, 0, 100, 104, True, False)
    return Scan(o, 322 << 16, 0xFFFF, 16, 98, 105, 1, b)


# Raw EEPROM snapshots from the isolated Station pair.
S = (0x23E01F, 33423360, 573440, 532480, 33538559)
F = (0x245015, 0, 573440, 532480, 33538559)
B1 = Board("meter1", 1, S, S, "boot", "id", True, 0)
B6 = Board("meter6", 6, F, F, "boot", "id", True, 0)
PLAN = Contract((B1, B6), "original", Scale.SHADOW, 10)


def test_indications() -> None:
    assert fields(S[0]) == (31, 496, 4)
    assert fields(F[0]) == (21, 552, 4)
    assert fields(0x100) == (-256, 0, 0)
    assert fields(0x1FF) == (-1, 0, 0)
    result = Audit(PLAN).observe((sample(B1), sample(B6)), 106)
    assert result.state is State.ORIGINAL
    assert result.amperes is not None
    assert result.amperes[0] == pytest.approx(0.1754058837890625)
    assert result.scans[0].power_word == 65535
    assert equivalent({"sum_a": 0.35, "branch_a": 0.35, "sum_w": -0.15}) == {
        "sum_a": 0.175,
        "branch_a": 0.175,
        "sum_w": -0.15,
    }


def test_invalidity_latches_both_channels() -> None:
    a, b = sample(B1), sample(B6)
    for bad in (
        replace(a, word=1 << 31),
        replace(a, fault_word=2),
        replace(a, pre_ns=0),
        replace(a, post_ns=107),
        replace(a, post_ns=99),
        replace(a, pre_ns=101),
        replace(a, epoch=replace(a.epoch, corrections=1)),
        replace(a, epoch=replace(a.epoch, scale=Scale.LEGACY)),
        replace(a, epoch=replace(a.epoch, board=replace(B1, boot="new"))),
        replace(a, epoch=replace(a.epoch, board=replace(B1, locked=False))),
        replace(a, epoch=replace(a.epoch, board=replace(B1, identity="wrong"))),
    ):
        audit = Audit(PLAN)
        assert audit.observe((bad, b), 106).amperes is None
        assert audit.observe((a, b), 106).amperes is None
    audit = Audit(PLAN)
    assert audit.observe((a, b), 106).amperes
    assert audit.observe((a, b), 106).state is State.STALE


def test_trial_requires_a_distinct_epoch_and_no_software_offset() -> None:
    trial = replace(B1, active=(0x23E020, *S[1:]), writes=1)
    contract = replace(PLAN, boards=(trial, B6), calibration="B")
    a, b = sample(trial), sample(B6)
    pair = (
        replace(a, epoch=replace(a.epoch, calibration="B")),
        replace(b, epoch=replace(b.epoch, calibration="B")),
    )
    assert Audit(contract).observe(pair, 106).state is State.VOLATILE
    reset = replace(pair[0], epoch=replace(pair[0].epoch, board=B1), after=B1)
    assert Audit(contract).observe((reset, pair[1]), 106).state is State.RESET
    assert Audit(PLAN).observe(pair, 106).amperes is None


def test_projection_only_applies_to_original_motor_profile() -> None:
    projected = equivalent({"branch_a": 0.35})
    with pytest.raises(ValueError):
        equivalent(projected)
    with pytest.raises(ValueError):
        equivalent({"sum_a": True})
    assert fields(0x23E021) == (33, 496, 4)
