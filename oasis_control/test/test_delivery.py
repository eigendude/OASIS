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

from oasis_control.train.delivery import DecisionTrace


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
