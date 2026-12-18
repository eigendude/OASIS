################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import csv
from pathlib import Path

import pytest

from oasis_control.traction import qualification as q
from oasis_control.traction.maintenance import Work


def fixture(
    state: str = "latched", fault: bool = False, retain: bool = False
) -> list[list[str]]:
    result: list[list[str]] = []
    start: int = 0
    stop: bool = state == "latched"
    active: bool = state in ("forward", "reverse")
    phases: list[str] = ["calibrate", "calibrate", "pre"]
    phases.append("trip")
    if not fault:
        phases.extend(["isolated", "test", "test"])
    phases.extend(["post", "idle", "check", "check"])
    for i, phase in enumerate(phases):
        length: int = 2 * q.MIN_RATE
        gate: bool = phase == "pre" and active
        live: bool = gate
        hold: bool = stop or (phase != "pre" and (phase != "idle" or fault or retain))
        bits: list[bool] = [
            gate,
            gate and state == "reverse",
            gate,
            gate,
            live,
            live,
            not live,
            not live,
            False,
            True,
            stop,
            hold,
            phase in ("trip", "test"),
        ]
        if phase in ("calibrate", "check"):
            bits[:6] = [i in (1, len(phases) - 1)] * 6
        if phase == "trip":
            length = q.MIN_RATE // 20
        if phase == "test" and i == 5:
            length = 1
        result.append([str(start), str(length), phase] + [str(int(x)) for x in bits])
        start += length
    return result


def test_all_operations_have_cases() -> None:
    assert {w.value for w in Work} <= set(q.PLANNED)
    assert not set(q.PLANNED).intersection(q.FAULTS)


@pytest.mark.parametrize("state", q.STATES)
@pytest.mark.parametrize("fault", [True, False])
def test_valid_controls(state: str, fault: bool) -> None:
    assert q.screen(fixture(state, fault), q.MIN_RATE, state, fault=fault) == q.Result(
        0, 50_000
    )


def test_one_raw_sample_and_controls() -> None:
    rows: list[list[str]] = fixture()
    rows[5][3] = "1"
    assert q.screen(rows, q.MIN_RATE, "latched").raw == 1
    with pytest.raises(ValueError):
        q.screen(fixture("idle"), q.MIN_RATE, "forward")
    with pytest.raises(ValueError):
        q.screen(fixture("reverse"), q.MIN_RATE, "forward")
    with pytest.raises(ValueError):
        q.screen(fixture("idle"), q.MIN_RATE - 1, "idle")


@pytest.mark.parametrize("field", [0, 1, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15])
def test_no_pass_on_gap_or_single_pulse(field: int) -> None:
    rows: list[list[str]] = fixture()
    rows[5][field] = str(int(not int(rows[5][field])))
    with pytest.raises(ValueError):
        q.screen(rows, q.MIN_RATE, "latched")


def retime(rows: list[list[str]]) -> None:
    start: int = 0
    for row in rows:
        row[0] = str(start)
        start += int(row[1])


def test_one_sample_is_not_a_test_window() -> None:
    rows: list[list[str]] = fixture()
    del rows[6]
    retime(rows)
    with pytest.raises(ValueError, match="window"):
        q.screen(rows, q.MIN_RATE, "latched")


def test_interrupted_programming_cannot_release() -> None:
    assert (
        q.screen(fixture("idle", retain=True), q.MIN_RATE, "idle", retain=True).raw == 0
    )
    with pytest.raises(ValueError, match="inhibit"):
        q.screen(fixture("idle"), q.MIN_RATE, "idle", retain=True)


@pytest.mark.parametrize(
    "issue",
    ["no_load", "early", "late", "reclose", "missing_event", "polarity", "drop_stop"],
)
def test_real_trip_required(issue: str) -> None:
    rows: list[list[str]] = fixture("reverse", True)
    if issue == "no_load":
        rows[2][7] = "0"
    elif issue == "early":
        rows[2][14] = "1"
    elif issue == "late":
        rows[3][1] = str(q.TRIP_MS * q.MIN_RATE // 1000 + 1)
    elif issue == "reclose":
        rows.insert(4, rows[3].copy())
        rows[4][9] = "0"
    elif issue == "missing_event":
        rows[3][15] = "0"
    elif issue == "polarity":
        rows[2][4] = "0"
    else:
        rows[3][13] = "1"
    retime(rows)
    with pytest.raises(ValueError):
        q.screen(rows, q.MIN_RATE, "reverse", fault=True)


def test_screen_requires_distinct_native_evidence(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    native: Path = tmp_path / "conductor_restart-idle.bin"
    native.write_bytes(b"synthetic")
    for state in q.STATES:
        path: Path = tmp_path / f"conductor_restart-{state}.csv"
        path.with_suffix(".bin").write_bytes(native.read_bytes())
        with path.open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow(["rate_hz", q.MIN_RATE])
            out.writerow(
                [
                    "case",
                    "conductor_restart",
                    "idle" if state == "reverse" else state,
                    "a" * 64,
                    "b" * 64,
                    "c" * 64,
                    q.digest(native),
                ]
            )
            out.writerow(q.HEADER)
            out.writerows(fixture(state))
    assert not q.review(tmp_path)
    summary: str = capsys.readouterr().out
    assert "idle,screened" in summary
    assert "forward,reject,Duplicate" in summary and "reverse,reject,Missing" in summary
    assert "bridge_restart,idle,missing" in summary
    native.write_bytes(b"modified")
    assert not q.review(tmp_path)
    assert "idle,reject,Duplicate or altered" in capsys.readouterr().out


def test_stop_requires_independent_latch() -> None:
    with pytest.raises(ValueError, match="Hard stop"):
        q.screen(fixture("idle", True), q.MIN_RATE, "idle", fault=True, hard_stop=True)


def test_opening_transition_and_no_drive_before_close() -> None:
    rows: list[list[str]] = fixture("forward")
    rows.insert(2, fixture("idle")[2])
    retime(rows)
    assert q.screen(rows, q.MIN_RATE, "forward").raw == 0
    rows[2][3] = "1"
    with pytest.raises(ValueError, match="Dummy"):
        q.screen(rows, q.MIN_RATE, "forward")


def test_no_clear_during_monitor_check() -> None:
    rows: list[list[str]] = fixture()
    rows[-1][13] = "0"
    with pytest.raises(ValueError, match="released"):
        q.screen(rows, q.MIN_RATE, "latched")


def test_idle_trip_cannot_reverse_hold() -> None:
    rows: list[list[str]] = fixture("idle", True)
    rows.insert(4, rows[3].copy())
    rows[4][14] = "0"
    retime(rows)
    with pytest.raises(ValueError, match="Inhibit dropped"):
        q.screen(rows, q.MIN_RATE, "idle", fault=True)
