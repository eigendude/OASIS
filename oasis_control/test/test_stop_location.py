# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Optical failure reports using local fixtures and no control endpoint."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.train.stop_location import MS
from oasis_control.train.stop_location import Estimate
from oasis_control.train.stop_location import StopHistory
from oasis_control.train.track import JOINTS


CUT: int = 1798268266862062615
START: int = CUT - 9000 * MS
END: int = CUT + 3000 * MS
RAILS: tuple[float, ...] = tuple(x / 1000 for x in JOINTS)
KEY: str = "a" * 32


def failure() -> dict[str, Any]:
    return {
        "resident": KEY,
        "session": START,
        "closed_ns": END,
        "operation": "drive-106-0-0",
        "outcome": "failed",
        "failure": "Sustained current",
        "withdrawn": True,
        "owner": {
            "stop_ns": CUT,
            "reason": "Sustained current",
            "protected": True,
            "estop": True,
        },
    }


def add(history: StopHistory, delta: int, age: int, pos: float, mask: int = 10) -> None:
    t: int = CUT + delta * MS
    history.tracks.append(Estimate(t, pos, 0.62, 0.0002, mask))
    state: str = "recent" if age <= 100 else "predicted"
    history.status(f"{t} {state} {t - age * MS} {mask}")


def test_far_turn() -> None:
    history: StopHistory = StopHistory()
    history.survey(RAILS)
    add(history, 1200, 50, RAILS[37])
    add(history, 850, 60, RAILS[35])
    add(history, -20, 120, RAILS[34])
    add(history, -2100, 90, RAILS[33])
    add(history, -20, 120, RAILS[34])
    report: dict[str, Any] = history.report(START, CUT, END)
    assert len(report["samples"]) == 2
    assert report["near_withdrawal"]["position_m"] == RAILS[34]
    assert report["after_withdrawal"]["position_m"] == RAILS[35]
    assert "far turn J34–J35" in report["lines"][0]
    assert "predicted · Hallway+Kinect" in report["lines"][0]
    assert "observation -140.0 ms" in report["lines"][0]
    assert "After withdrawal" in report["lines"][1]


@pytest.mark.parametrize("joint", [0, 7, 21, 30, 39, 45, 52, 60, 77])
def test_seam(joint: int) -> None:
    history: StopHistory = StopHistory()
    history.survey(RAILS)
    add(history, -1, 60, RAILS[joint] + 0.001)
    line: str = history.report(START, CUT, END)["lines"][0]
    assert f"J{joint}–J{(joint + 1) % 78}" in line


def test_stale_unsupported_and_reacquired() -> None:
    history: StopHistory = StopHistory()
    add(history, -700, 75, 1.0)
    add(history, -10, 500, 4.0)
    add(history, 10, 60, 2.0)
    history.status(f"{CUT} lost 0 0")
    history.status("unfinished")
    report: dict[str, Any] = history.report(START, CUT, END)
    assert "near_withdrawal" not in report and "after_withdrawal" not in report
    assert report["last_supported"]["position_m"] == 1.0
    assert "survey unavailable" in report["lines"][0]
    assert "last supported" in report["lines"][0]
    assert not history.report(CUT - 600 * MS, CUT, END).get("last_supported")


def test_lost_takes_precedence() -> None:
    history: StopHistory = StopHistory()
    add(history, -25, 75, 1.0)
    history.status(f"{CUT} lost 0 0")
    assert "last_supported" in history.report(START, CUT, END)


@pytest.mark.parametrize(
    "case",
    [
        "stale",
        "future",
        "early",
        "status",
        "camera",
        "duplicate",
        "nonfinite",
        "survey",
        "outside",
        "conflict",
    ],
)
def test_invalid(case: str) -> None:
    history: StopHistory = StopHistory()
    history.survey(RAILS)
    add(history, -15, {"future": -2, "stale": 450}.get(case, 60), 0.1)
    if case == "early":
        assert not history.report(CUT - 20 * MS, CUT, END)["samples"]
        return
    if case == "status":
        history.support.clear()
        history.status(f"{CUT - 15 * MS + 1} recent {CUT - 75 * MS} 10")
    if case == "camera":
        history.support.clear()
        history.status(f"{CUT - 15 * MS} recent {CUT - 75 * MS} 2")
    if case == "duplicate":
        add(history, -15, 60, 0.9)
    if case == "conflict":
        history.status(f"{CUT - 15 * MS} lost 0 0")
    if case in ("outside", "nonfinite"):
        history.tracks.clear()
        add(history, -15, 60, RAILS[-1] if case == "outside" else float("nan"))
    if case == "survey":
        history.survey((*RAILS[:-1], RAILS[-1] + 0.1))
    assert "near_withdrawal" not in history.report(START, CUT, END)


@pytest.mark.parametrize("helper", ["works", "missing", "broken", "hung"])
def test_failure_reporting(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    helper: str,
) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    release: Mock = Mock()
    monkeypatch.setattr(attend, "finish_request", release)
    optical: Path = tmp_path / "optical"
    history: StopHistory = StopHistory()
    history.survey(RAILS)
    add(history, -20, 60, RAILS[32])
    report: str = json.dumps(history.report(START, CUT, END))
    if helper != "missing":
        program: str = {
            "works": f"assert json.loads(input()) == {[START, CUT, END]!r}\nprint({report!r})",
            "broken": "print('no json')",
            "hung": "time.sleep(15)",
        }[helper]
        optical.write_text(f"#!{sys.executable}\nimport json, time\n{program}\n")
        optical.chmod(0o700)
    ticket: dict[str, Any] = failure()
    command: list[str] = [
        sys.executable,
        "-IBS",
        "-c",
        f"print({json.dumps(ticket)!r});raise SystemExit(7)",
    ]
    path: Path = tmp_path / "outstanding.json"
    with pytest.raises(SystemExit) as result:
        attend.monitor(command, KEY, path, {"ready": True})
    assert result.value.code == 7
    release.assert_called_once_with(path, KEY)
    stderr: str = capsys.readouterr().err
    assert "Sustained current" in stderr and "E-stop latched" in stderr
    if helper != "works":
        assert "Optical location unavailable" in stderr
        return
    assert stderr.index("No outstanding request") < stderr.index("far turn J32–J33")
    # A later last reads the same closed record with no tracker running
    optical.unlink()
    monkeypatch.setattr(sys, "argv", ["train", "last"])
    raw: bytes = (json.dumps(ticket) + "\n").encode()
    mock: Mock = Mock(return_value=subprocess.CompletedProcess([], 0, stdout=raw))
    monkeypatch.setattr(attend.subprocess, "run", mock)
    with pytest.raises(SystemExit) as read:
        attend.main()
    assert read.value.code == 0
    output = capsys.readouterr()
    assert output.out.encode() == raw and "far turn J32" in output.err
    ticket["owner"]["stop_ns"] -= 1
    mock.return_value.stdout = json.dumps(ticket).encode()
    with pytest.raises(SystemExit):
        attend.main()
    assert "far turn" not in capsys.readouterr().err


def test_no_cut_time(capsys: pytest.CaptureFixture[str]) -> None:
    record: dict[str, Any] = failure()
    del record["owner"]["stop_ns"]
    observer: Mock = Mock()
    attend.show_location(record, observer)
    observer.communicate.assert_not_called()
    assert "missing withdrawal time" in capsys.readouterr().err


def test_t0_link_and_trailing_status() -> None:
    history: StopHistory = StopHistory()
    for frame in ("world", "WORLD", "J1", "J1_base", ""):
        history.receive_survey(frame, RAILS)
        assert not history.joints
    history.receive_survey("T0", RAILS[:-1])
    assert not history.joints
    history.receive_survey("T0", RAILS)
    assert history.joints == RAILS
    add(history, -45, 65, RAILS[34])
    history.status(f"{CUT} recent {CUT - 50 * MS} 10")
    assert len(history.joints) == 79
    assert history.current(START, CUT)["position_m"] == RAILS[34]
    assert history.current(START, CUT)["ns"] == CUT - 45 * MS
    assert "near_withdrawal" not in history.report(START, CUT, END)
    assert not history.current(START, CUT + 60 * MS)
    history.status(f"{CUT + 1} lost 0 0")
    assert not history.current(START, CUT + 1)


def test_live_meter_display() -> None:
    line: str = attend.drive_status(
        {
            "phase": "run",
            "programmed": 106,
            "observed_pwm": 102,
            "feed": {"station": 0.12, "far": 0.22, "station_w": -0.08, "far_w": 0.4},
        }
    )
    assert "timer PWM 102" in line and "120.0/220.0" in line and "-0.080/+0.400" in line
