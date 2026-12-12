################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Binary passage timing, incomplete observations and false lap prevention."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

from oasis_control.train import topics
from oasis_control.train.analysis import derive
from oasis_control.train.passages import Passage
from oasis_control.train.passages import PassageDetector
from oasis_control.train.passages import Transition
from oasis_control.train.record import Record


def _feed(detector: PassageDetector, readings: str) -> list[Transition]:
    events: list[Transition] = []
    for i, flag in enumerate(readings, 1):
        events.extend(detector.observe(flag == "1", i * 10, i * 10 + 1))
    return events


def test_first_observation_time_and_confirmation_are_distinct() -> None:
    detector: PassageDetector = PassageDetector(2, 30)
    events: list[Transition] = _feed(detector, "11000110011")
    assert events[1:3] == [
        Transition("obscured", 30, 41),
        Transition("visible", 60, 71),
    ]
    assert detector.passages == [
        Passage(30, 60, "complete"),
        Passage(80, 100, "complete"),
    ]
    assert [p.duration_ns for p in detector.passages] == [30, 20]
    assert detector.finish(115) == []


def test_initial_occlusion_and_unfinished_reverse_are_fragments() -> None:
    detector: PassageDetector = PassageDetector()
    _feed(detector, "00111000")
    assert detector.finish(90)[0].kind == "incomplete"
    assert detector.passages == [
        Passage(None, 30, "initial_occlusion"),
        Passage(60, None, "incomplete"),
    ]


def test_single_glitch_and_brief_false_clear_do_not_split_a_pass() -> None:
    detector: PassageDetector = PassageDetector()
    events: list[Transition] = _feed(detector, "110110010011")
    assert [e.kind for e in events].count("debounced") == 2
    assert detector.passages == [Passage(60, 110, "complete")]
    direct: PassageDetector = PassageDetector(debounce=1)
    _feed(direct, "101")
    assert direct.passages == [Passage(20, 30, "complete")]


@pytest.mark.parametrize(
    ("stamp", "receipt", "kind"),
    [
        (None, 51, "missing_stamp"),
        (40, 51, "nonmonotonic_stamp"),
        (35, 51, "nonmonotonic_stamp"),
        (50, 101, "stale_or_clock_skew"),
        (100, 101, "gap"),
        (50, 39, "receipt_clock_jump"),
    ],
)
def test_bad_observation_cannot_bridge_an_occlusion(
    stamp: int | None, receipt: int, kind: str
) -> None:
    detector: PassageDetector = PassageDetector(2, 30)
    _feed(detector, "1100")
    assert detector.observe(True, stamp, receipt)[0].kind == kind
    detector.observe(True, 110, 111)
    detector.observe(True, 120, 121)
    assert all(p.duration_ns is None for p in detector.passages)


def test_missing_and_stale_final_observations() -> None:
    detector: PassageDetector = PassageDetector(2, 30)
    assert detector.finish(50)[0].kind == "missing"
    _feed(detector, "11")
    assert detector.finish(90)[0].kind == "stale"
    with pytest.raises(ValueError):
        PassageDetector(0)


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        ("free", "candidate"),
        ("reverse", "ambiguous_motion"),
        ("estop", "ambiguous_motion"),
        ("park", "ambiguous_motion"),
        ("stop", "ambiguous_motion"),
        ("missing", "unknown_motion"),
        ("dropped", "discontinuous"),
    ],
)
def test_laps_are_only_candidates_and_exclude_reversals(
    tmp_path: Path, change: str, expected: str
) -> None:
    records: list[Record] = []
    for index, flag in enumerate("11001111110011", 1):
        stamp: int = index * 100_000_000
        sequence: int = index + int(change == "dropped" and index >= 8)
        records.append(
            Record(
                topics.CHECKERBOARD,
                stamp + 1,
                {"data": flag == "1"},
                stamp,
                sequence=sequence,
            )
        )
        if change != "missing":
            reverse: bool = change == "reverse" and index >= 8
            records.append(
                Record(
                    topics.TRACTION,
                    stamp + 2,
                    {
                        "reverse": reverse,
                        "estop": change == "estop" and index == 8,
                        "awaiting_neutral": False,
                        "mode": "park" if change == "park" else "free",
                        "duty_cycle": (
                            0.0
                            if change == "stop" and index == 8
                            else (-0.1 if reverse else 0.1)
                        ),
                    },
                    stamp,
                )
            )
    derive(records, tmp_path, 2, 500_000_000, records[-1].received_ns)
    with (tmp_path / "laps.csv").open() as csv_file:
        (row,) = csv.DictReader(csv_file)
    assert row["status"] == expected
    assert row["interval_ns"] == "800000000"
    assert row["candidate_laps_per_minute"] == (
        "75.0" if expected == "candidate" else ""
    )
