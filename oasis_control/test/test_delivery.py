################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Decision timing uses distinct captures, not the polling interval."""

from __future__ import annotations

import csv
from pathlib import Path

from oasis_control.train import topics
from oasis_control.train.delivery import DecisionTrace
from oasis_control.train.delivery import pending_control


def test_delivery(tmp_path: Path) -> None:
    trace = DecisionTrace(tmp_path / "age.csv")
    trace.decision(1)
    trace.receive(100, 115, 119, 120, 123)
    trace.receive(167, 352, 360, 367, 369)
    trace.receive(167, 360, 361, 370, 372)
    trace.decision(375)
    assert not trace.path.exists()
    trace.save()
    with trace.path.open() as fd:
        rows = list(csv.DictReader(fd))
    assert [r["event"] for r in rows] == ["receive", "receive", "unchanged", "decision"]
    assert rows[0]["previous_age_ns"] == "0"
    assert rows[1]["current_age_ns"] == "200"
    assert rows[1]["previous_age_ns"] == "267"
    assert rows[3]["previous_age_ns"] == "275"
    assert rows[3]["current_age_ns"] == "208"


def test_command_and_callback_cut_at_first_zero(tmp_path: Path) -> None:
    import json

    trace: DecisionTrace = DecisionTrace(tmp_path / "driver.csv")
    trace.dispatch("station", 90, 95, 96, 99)
    trace.command("driver", "SET_VOLTAGE", 2.785, "cruise", 100, 101)
    trace.command("driver", "CANCEL", 0, "camera_timeout", 120, 122)
    trace.dispatch("station", 105, 110, 125, 128)
    trace.dispatch("adc", 115, 119, 119, 130)
    trace.dispatch("station", 116, 124, 130, 132)
    trace.dispatch("missing", 119, 0, 121, 140)
    trace.command("driver", "RELEASE", 0, "released", 150, 151)
    trace.save()
    first, second = [
        json.loads(line)
        for line in trace.path.with_suffix(".incidents.jsonl").read_text().splitlines()
    ]
    assert first["commands"] == [
        [100, 101, "SET_VOLTAGE", 2.785, "cruise"],
        [120, 122, "CANCEL", 0, "camera_timeout"],
    ]
    assert first["callbacks"] == [["station", 90, 95, 96, 99]]
    assert first["received_before_zero_processed_later"] == [
        ["station", 105, 110, 125, 128],
        ["adc", 115, 119, 119, 130],
    ]
    assert second["received_before_zero_processed_later"] == []


def test_renewal_trace_records_actual_due_off_loop(tmp_path: Path) -> None:
    trace: DecisionTrace = DecisionTrace(tmp_path / "driver.csv")
    trace.renewal(4, "HEARTBEAT", 170, 181, 182)
    trace.renewal(5, "SET_VOLTAGE", 170, 183, 184)
    report: Path = tmp_path / "driver.renewals.csv"
    assert not report.exists()
    trace.save()
    with report.open() as stream:
        assert list(csv.reader(stream))[1:] == [
            ["4", "HEARTBEAT", "170", "181", "182"],
            ["5", "SET_VOLTAGE", "170", "183", "184"],
        ]


def test_l90_pending_before_blocking_heartbeat() -> None:
    """Actual source and heartbeat times relative to the L90 driver cancel."""
    cancel = 1_797_451_588_761_712_407
    now = 1_797_451_588_601_311_901
    due = 1_797_451_588_548_340_702
    source = cancel - 285_056_000
    queued = cancel - 267_801_000
    deadline = source + 250_000_000
    deadlines = {
        topics.STATUS: deadline,
        topics.INPUT: cancel - 267_140_000 + 250_000_000,
    }
    assert queued < now and deadline - now > 100_000_000
    assert pending_control(deadlines, now, due) == (topics.STATUS, topics.INPUT)
    assert deadlines[topics.STATUS] == deadline
    assert pending_control(deadlines, now, now + 1) == ()
    assert (
        pending_control(
            {topics.INPUT: now + 220_000_000, topics.STATUS: now + 245_000_000},
            now,
            due,
        )
        == ()
    )


def test_l94_queued_scan_precedes_status_and_archive() -> None:
    # Last scan at -375 ms, its successor received at -274 ms.
    # The original callback came at -4 ms, already too late.
    now = 1_000_000_000 - 140_000_000
    first, second = topics.METERS
    deadlines = {
        first: 875_000_000,
        second: 885_000_000,
        topics.STATUS: 980_000_000,
        topics.INPUT: 1_070_000_000,
        topics.ADC: 940_000_000,
    }
    assert pending_control(deadlines, now, now) == (
        first,
        second,
        topics.ADC,
        topics.STATUS,
    )
    assert deadlines[first] > now
