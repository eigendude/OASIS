# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise producer coverage independently of exposure ordering and endpoints."""

import pytest

from oasis_control.measurement.optical_tape import covers
from oasis_control.measurement.optical_tape import reconcile
from oasis_control.measurement.optical_tape import spans


T: int = 1798499933295601818


def test_revise_after_query() -> None:
    preview = f"71 {T} event 89 4 provisional"
    query = f"72 {T + 1} query 90 publish"
    correction = f"73 {T + 2} event 89 4 replace"
    retract = f"74 {T + 3} retract 75 16 timeout"
    rows = reconcile(
        {
            "mac": [preview, correction, retract],
            "relay": [preview + "\n", query, correction],
        }
    )
    assert [r.payload for r in rows] == [preview, query, correction, retract]
    assert rows[2].paths == ("mac", "relay")
    assert covers(rows, T, T + 3)
    assert not covers(rows, T - 1, T + 3)
    assert not covers(rows, T, T + 4)


def test_gaps_and_resets() -> None:
    rows = reconcile({"mac": ["1 3 query", "2 5 drop", "4 7 query", "5 9 event"]})
    assert len(spans(rows)) == 2
    assert not covers(rows, 5, 7)
    assert covers(rows, 7, 9)
    assert not covers([], 1, 3)
    for end in (["3 6 clock-reset", "4 7 query"], ["3 2 query", "4 6 query"]):
        rows = reconcile({"mac": ["1 3 query", "2 5 query", *end]})
        assert not covers(rows, 3, 7)
    assert not covers(rows, 3, 5)


def test_conflicts_and_invalid_times() -> None:
    with pytest.raises(ValueError, match="conflicting"):
        reconcile({"a": ["1 2 query"], "b": ["1 2 drop"]})
    for sample in (["1 2 query"] * 2, ["1 0 query"], ["1 1 query\n2 2 event"]):
        with pytest.raises(ValueError):
            reconcile({"mac": sample})
    with pytest.raises(ValueError):
        covers([], T, T)
