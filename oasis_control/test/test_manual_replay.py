################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check manual conversion against the original decisions, without ROS I/O."""

from __future__ import annotations

import json
import os
from pathlib import Path
from test.test_kid_mode import _make_station_input
from test.test_train_replay import CASES
from types import SimpleNamespace
from typing import Any

import pytest

from oasis_control.train import topics


# Some accepted decisions have no corresponding pad report in these exports
UNMATCHED: dict[str, int] = {
    "1844fd65": 9,
    "7d8550ba": 6,
    "0e95e614": 7,
    "b8a6b7fd": 11,
}


@pytest.mark.parametrize("name", [case[0] for case in CASES])
def test_accepted_manual_commands(name: str) -> None:
    root: Path = Path(
        os.environ.get("TRAIN_FIXTURES", "~/train-data/sessions")
    ).expanduser()
    path: Path = root / name / "samples.jsonl"
    if not path.exists() and "TRAIN_FIXTURES" not in os.environ:
        pytest.skip("External train telemetry unavailable")

    # Join either arrival order by device and exact hardware stamp. A
    # mid-drive recording may lack the initial neutral and ownership history.
    reports: dict[tuple[str, int], dict[str, Any]] = {}
    decisions: list[dict[str, Any]] = []
    with path.open() as samples:
        for line in samples:
            row: dict[str, Any] = json.loads(line)
            msg: dict[str, Any] = row["message"]
            if row["topic"] == topics.INPUT:
                stamp: dict[str, int] = msg["header"]["stamp"]
                ns: int = stamp["sec"] * 10**9 + stamp["nanosec"]
                reports[(msg["address"], ns)] = msg
            elif row["topic"] == topics.TRACTION and msg["input_accepted"]:
                decisions.append(msg)

    station, _, motor = _make_station_input()
    missing: int = 0
    for decision in decisions:
        key: tuple[str, int] = (decision["input_address"], decision["input_stamp_ns"])
        if key not in reports:
            missing += 1
            continue
        # Exercise the original accepted-report entry point with a fake motor
        station._apply_driver_report(
            json.loads(
                json.dumps(reports[key]), object_hook=lambda d: SimpleNamespace(**d)
            )
        )
        assert station.mode == decision["mode"]
        assert station.requested_command == pytest.approx(
            decision["requested_command"], rel=1e-9
        )
        assert station.target_voltage == pytest.approx(
            decision["target_voltage"], rel=1e-9
        )
        assert motor.direction == decision["reverse"]
        duty: float = -motor.pwm if motor.direction else motor.pwm
        assert duty == pytest.approx(decision["duty_cycle"], rel=1e-9)

    assert len(decisions) > missing
    assert missing == UNMATCHED.get(name[-8:], 0)
