################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Operator lifecycle, evidence ordering and local attendance without ROS."""

import os
import time
from pathlib import Path

import pytest

from oasis_control.cli.train import Attendance
from oasis_control.cli.train import prepare
from oasis_control.cli.train import select_route
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.operation import rest


POLICY: Row = {
    "frames": 8,
    "gap_s": 0.2,
    "rest_frames": 3,
    "rest_s": 0.2,
    "spread_mm": 1,
    "power_s": 1,
    "current_pairs": 3,
    "irms": IRMS,
    "sum_a": 0.175,
    "support_s": 0.8,
    "sum_w": -0.2,
    "ignore_s": 1,
    "settle_s": 0.2,
    "stall_s": 0.5,
    "advance_mm": 2,
    "depart_mm": 6,
    "entry_mm": 60,
}
MOCK: Row = {
    "route": [0, 45, 48, 45, 0],
    "seconds": 50,
    "policy": POLICY,
    "legs": [
        {"kind": k, "budget_s": 1 if k == "depart" else 10}
        for k in ("origin", "depart", "hold", "park")
    ],
}


def test_selection() -> None:
    assert select_route("lap", 1, None) == "lap"
    assert select_route("lap", 1, 55) == "lap-55"
    assert select_route("laps", 1, None) == "laps-1"
    assert select_route("laps", 5, 77) == "laps-5-77"
    assert select_route("observe", 3, None) == "observe-3"


@pytest.mark.parametrize("failure", ["close", "stall", "old", "duplicate"])
def test_console(monkeypatch: pytest.MonkeyPatch, failure: str) -> None:
    read, write = os.pipe()
    try:
        pulse: Attendance = Attendance(read)
        stamp: int = time.time_ns()
        os.write(write, f"{stamp}\n".encode())
        pulse.check()
        if failure == "close":
            os.close(write)
        elif failure == "stall":
            monkeypatch.setattr(time, "monotonic", lambda: pulse.received + 0.25)
        elif failure == "old":
            monkeypatch.setattr(time, "time_ns", lambda: stamp + 300_000_000)
        else:
            os.write(write, f"{stamp}\n".encode())
        with pytest.raises(RuntimeError):
            pulse.check()
    finally:
        os.close(read)
        if failure != "close":
            os.close(write)


def test_unreviewed(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    index: Path = tmp_path / "routes"
    index.write_text("{}")
    index.chmod(0o400)
    monkeypatch.setenv("OASIS_TRAIN_ROUTES", str(index))
    with pytest.raises(ValueError):
        prepare(tmp_path, "lap")
    (tmp_path / "operation.pending").touch()
    with pytest.raises(RuntimeError):
        prepare(tmp_path, "lap")


def test_stationary() -> None:
    assert rest([(0, 2), (NS // 10, 2), (NS // 5, 2)], POLICY) == 2
    assert rest([(0, 2), (0, 2), (NS // 5, 2)], POLICY) is None
    assert rest([(0, 2), (NS // 10, 2), (NS, 2)], POLICY) is None


@pytest.mark.parametrize("case", ["late", "duplicate", "meter", "lost", "ok"])
def test_order(case: str) -> None:
    d: Operation = Operation(MOCK)
    d.start = NS
    d.advance(NS)
    d.origin = 80
    d.points.extend([(NS + 600_000_000, 80), (NS + 700_000_000, 76)])
    now: int = 2 * NS if case == "late" else NS + 850_000_000
    row: Row = {"kind": "station", "ns": NS + 800000000, "rear_m": 0.065}
    s: Row = {
        "index": 1,
        "pwm": 45,
        "programmed": 45,
        "confirmed_ns": NS + 10,
        "phase": "run",
        "observer": True,
        "camera_progress_ns": now,
        "view": {"ns": now, "pipeline_valid": True},
        "estop": False,
        "fault": "",
        "inputs": [row],
    }
    if case == "meter":
        for t in (1, 2):
            d.electrical(NS + t, [0, 0, 0.15, 0.15, 0, 0])
        s["inputs"].append(
            {"kind": "raw", "ns": now, "irms": IRMS, "values": [0, 0, 0.15, 0.15, 0, 0]}
        )
    if case == "duplicate":
        s["inputs"].append(row)
    if case == "lost":
        d.advance(NS + 100)
        d.advance(NS + 200)
        d.parking = True
        row.pop("rear_m")
        s.update(index=3, confirmed_ns=NS + 300)
    reply: Row = d.step(s, now)
    if case in ("duplicate", "lost"):
        assert reply == {"index": d.index} and not d.points
    elif case == "ok":
        assert reply["index"] == 2 and d.power_start == NS
    else:
        assert "withdraw" in reply
        with pytest.raises(ValueError):
            d.step(s, now)


def test_sustained_history() -> None:
    d: Operation = Operation(MOCK)
    d.advance(NS)
    d.electrical(NS + 10, [0, 0, 0.15, 0.15, 0, 0])
    d.electrical(NS + 20, [0, 0, 0.15, 0.15, 0, 0])
    d.advance(NS + 30)
    with pytest.raises(ValueError, match="current"):
        d.electrical(NS + 40, [0, 0, 0.15, 0.15, 0, 0])


def test_preview_does_not_cancel_or_renew() -> None:
    from oasis_control.nodes.station_service import select_command

    renew: Row = {"action": "renew"}
    preview: Row = {"action": "preview"}
    stop: Row = {"action": "stop"}
    assert select_command([preview], False) == preview
    assert select_command([preview], True) == {}
    assert select_command([preview, renew], True) == renew
    assert select_command([preview, renew, stop], True) == stop
    assert select_command([renew, renew], True) == stop
    failed: Row = {"action": "stop", "session": 17, "failed": True}
    assert select_command([renew, failed], True, 18) == stop
    assert select_command([stop, failed, renew], True, 17) == failed
    assert select_command([renew, preview, failed], True, 17) == failed
    assert select_command([preview, {"action": "park"}, renew], True) == renew


@pytest.mark.parametrize(
    "offset,accepted", [(-1, False), (0, False), (7, True), (24, False)]
)
def test_origin_confirmation_in_transit(offset: int, accepted: bool) -> None:
    drive: Operation = Operation(MOCK)
    first: Row = {
        "index": 0,
        "pwm": 0,
        "programmed": 0,
        "phase": "run",
        "observer": True,
        "camera_progress_ns": NS,
        "view": {"ns": NS, "pipeline_valid": True},
        "estop": False,
        "fault": "",
        "inputs": [],
        "confirmed_ns": 0,
        "zero_ns": 0,
        "client_run_ns": NS,
    }
    assert drive.step(first, NS + 12) == {"index": 0}
    second: Row = {**first, "confirmed_ns": NS + offset, "zero_ns": NS + offset}
    second.pop("client_run_ns")
    result = drive.step(second, NS + 21)
    assert ("withdraw" not in result) == accepted
    assert drive.enter == NS + 12
    assert drive.progress == NS + 12


def test_origin_early_confirmation_cannot_authorize() -> None:
    drive: Operation = Operation(MOCK)
    drive.legs = [{**drive.legs[0], "hold_s": 0}, *drive.legs[1:]]
    drive.policy = {**drive.policy, "origin_mm": [15, 100]}
    drive.points.extend([(NS, 80), (NS + NS // 10, 80), (NS + NS // 5, 80)])
    s: Row = {
        "index": 0,
        "pwm": 0,
        "programmed": 0,
        "phase": "run",
        "observer": True,
        "camera_progress_ns": NS,
        "view": {"ns": NS + NS // 5, "pipeline_valid": True},
        "estop": False,
        "fault": "",
        "inputs": [],
        "confirmed_ns": NS + 1,
        "zero_ns": NS + 1,
        "client_run_ns": NS,
    }
    now = NS + NS // 5
    assert drive.step(s, now) == {"index": 0}
    assert drive.index == 0
    assert drive.step({**s, "zero_ns": now + 1}, now + 2)["index"] == 1


def origin_reply(stamp: int, age: int) -> Row:
    view: Row = {"ns": stamp - age, "kind": "station", "rear_m": 0.05}
    return {
        "phase": "run",
        "resident": "test",
        "supervision": "dualsense",
        "observer": True,
        "autonomous": True,
        "endpoint": True,
        "manual_owner": "",
        "stop_channel": {"session": 1},
        "session": 1,
        "fault": "",
        "estop": False,
        "index": 0,
        "pwm": 0,
        "duty": 0,
        "programmed": 0,
        "volts": 0,
        "tap_v": [0, 0],
        "confirmed_ns": NS + 1,
        "zero_ns": stamp - 1,
        "view": dict(view, pipeline_valid=True),
        "camera_progress_ns": stamp - 1,
        "inputs": [view],
    }


def origin_drive() -> Operation:
    drive: Operation = Operation(
        dict(
            MOCK,
            policy=dict(POLICY, origin_mm=[15, 100]),
            legs=[dict(MOCK["legs"][0], hold_s=1), *MOCK["legs"][1:]],
        )
    )
    drive.start = drive.enter = drive.progress = NS
    drive.points.extend([(NS, 50), (NS + NS // 10, 50), (NS + NS // 5, 50)])
    return drive


@pytest.mark.parametrize("age", [250000000, 250000001, 253191996])
def test_expiry_at_confirmed_rest(age: int) -> None:
    drive: Operation = origin_drive()
    assert drive.step(origin_reply(2 * NS, age), 2 * NS) == {
        "index": 0,
        "origin_expired_ns": age,
    }
    assert not drive.points and drive.progress == drive.enter == NS
    for i in range(1, 4):
        stamp: int = 2 * NS + i * (NS // 10)
        result: Row = drive.step(origin_reply(stamp, NS // 10), stamp)
        assert result["index"] == int(i == 3)
    assert result["requested"] == 45


@pytest.mark.parametrize(
    "change",
    [
        {"confirmed_ns": 0},
        {"duty": 0.1},
        {"tap_v": [0.01, 0.01]},
        {"volts": 0.01},
        {"programmed": 1},
        {"autonomous": False},
        {"endpoint": False},
        {"manual_owner": "pad"},
        {"stop_channel": None},
        {"stop_channel": {"session": 2}},
        {"resident": ""},
        {"estop": True},
        {"fault": "alarm"},
        {"zero_ns": NS},
        {"zero_ns": 2 * NS + 1},
        {"zero_ns": 2 * NS - NS // 4},
        {"return_requested": True},
    ],
)
def test_no_origin_wait_with_conflict(change: Row) -> None:
    drive: Operation = origin_drive()
    state: Row = origin_reply(2 * NS, NS // 4)
    assert "withdraw" in drive.step({**state, **change}, 2 * NS)


def test_camera_wait_limits() -> None:
    drive: Operation = origin_drive()
    assert "withdraw" in drive.step(origin_reply(11 * NS, NS // 4), 11 * NS)
    drive = origin_drive()
    assert drive.step(origin_reply(2 * NS, -1), 2 * NS) == {"index": 0}
    drive = origin_drive()
    drive.advance(NS)
    state: Row = origin_reply(2 * NS - 1, NS // 4)
    state.update(pwm=45, index=1, programmed=45, camera_progress_ns=NS)
    assert drive.step(state, 2 * NS - 1) == {"index": 1}
