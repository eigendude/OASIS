################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Owner intake, evidence freshness and crossing history with isolated output."""

import socket
import time
from types import SimpleNamespace
from typing import Any

import pytest

from oasis_control.measurement.optical import Optical
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import send
from oasis_control.nodes.station_service import StationService
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.vision import STALL_NS
from oasis_control.train.vision import Progress
from oasis_control.train.vision import advancing

from .test_operation import MOCK
from .test_operation import POLICY


NOW: int = 20 * NS


def frame(t: int, x: float | None = None) -> Row:
    f: Row = {"kind": "station", "ns": t, "clear": x is None, "pipeline_valid": True}
    if x is not None:
        f["rear_m"] = x / 1000
    return f


def drive_at(index: int) -> Operation:
    d: Operation = Operation(
        dict(
            MOCK,
            policy={**PROFILE["policy"], **POLICY},
            legs=[
                *MOCK["legs"][:2],
                {"kind": "flying", "budget_s": 26, "count": 1},
                dict(MOCK["legs"][-1], budget_s=55),
            ],
        )
    )
    d.start = d.enter = d.progress = NS
    d.index = index
    return d


def step(d: Operation, rows: list[Row], now: int = NOW, **overrides: Any) -> Row:
    p: int = d.route[d.index]
    state: Row = {
        "index": d.index,
        "pwm": p,
        "programmed": p,
        "phase": "run",
        "fault": "",
        "estop": False,
        "inputs": rows,
        "observer": True,
        "resident": "test",
        "supervision": "dualsense",
        "confirmed_ns": d.enter + 1,
        "view": next(
            (r for r in reversed(rows) if r["kind"] == "station"), frame(d.last_frame)
        ),
        "camera_progress_ns": now if rows else d.last_frame,
    }
    return d.step({**state, **overrides}, now)


def anchored() -> Operation:
    d: Operation = drive_at(2)
    event: Row = step(d, [frame(NOW - 200000000, 66), frame(NOW - 130000000, 30)])
    assert "crossing" in event and not d.laps
    assert step(d, [frame(NOW - 60000000), frame(NOW + 10000000)], NOW + 150000000) == {
        "index": 2
    }
    return d


def test_late_datagram(monkeypatch: pytest.MonkeyPatch) -> None:
    srv: Any = object.__new__(StationService)
    srv.stream = Progress()
    srv.info = Progress()
    optical: Optical = Optical()
    srv.view = {}
    srv.observer = SimpleNamespace(is_alive=lambda: True)
    srv.manager = SimpleNamespace(measurements=lambda r: {"rows": r, "overflow": False})
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        srv.camera = rx
        rx.setblocking(False)
        for i, age in enumerate([253211407, 186592741]):
            stamp: int = NOW - age
            monkeypatch.setattr(time, "time_ns", lambda: NOW - 4000000)
            assert send(
                tx,
                {
                    "kind": "shared",
                    "source": stamp,
                    "receipt": stamp + 100000000,
                    "done": stamp + 140000000,
                    "sequence": i,
                    "value": [None, True, None],
                    "fit": optical.observe(stamp, None, NOW),
                },
            )
            if not i:
                monkeypatch.setattr(time, "time_ns", lambda: NOW - 8000000)
                batch: Row = {"rows": srv.views(), "overflow": False}
                state: Row = {"view": srv.view}
        srv.collect(state, batch)
        assert [v["late"] for v in srv.receipts] == [False, True]
        assert [v["sequence"] for v in batch["rows"]] == [0, 1]
        assert state["view"] == batch["rows"][-1]
        assert state["camera_timing"]["source"] == NOW - 186592741
        assert step(drive_at(2), batch["rows"]) == {"index": 2}
        assert srv.views() == []


@pytest.mark.parametrize("age", [249999999, 250000000, 253211407, 253805286, 340000000])
@pytest.mark.parametrize("anchor", [True, False])
def test_circulation(age: int, anchor: bool) -> None:
    d: Operation = anchored()
    if not anchor:
        d.anchor = None
    stamp: int = d.last_frame
    now: int = stamp + age
    deadline: int = d.progress
    assert step(d, [], now) == {"index": 2}
    assert step(d, [frame(stamp + 100000000)], now + 30000000) == {"index": 2}
    assert d.laps == 0 and d.progress == deadline


def test_stalled_stream() -> None:
    d: Operation = anchored()
    start: int = d.last_frame
    assert step(d, [], start + STALL_NS - 1) == {"index": 2}
    assert step(d, [], start + STALL_NS) == {"index": 2}
    deadline: int = d.progress + 26 * NS
    assert step(d, [], deadline - 1, observer=False, view={}) == {"index": 2}
    assert (
        step(d, [], deadline, observer=False, view={})["withdraw"]
        == "Progress or exposure deadline"
    )


def test_backlog() -> None:
    stream: Progress = Progress()
    assert stream.observe(NOW - 120000000, NOW)
    for i in range(1, 9):
        assert stream.observe(NOW - 120000000 + i * 10000000, NOW + i * 100000000)
    assert not advancing(stream.caught_up, NOW + STALL_NS)
    assert not stream.observe(stream.source, NOW + NS)
    assert not stream.observe(NOW + NS + 1, NOW + NS)
    assert stream.observe(NOW + NS - 120000000, NOW + NS)
    assert advancing(stream.caught_up, NOW + NS)


@pytest.mark.parametrize(
    "fault",
    [
        "unknown",
        "disconnect",
        "order",
        "early",
        "clock",
        "corrupt",
        "missing",
    ],
)
def test_outage_and_valid_motion(fault: str) -> None:
    d: Operation = anchored()
    stamp: int = d.last_frame
    now: int = stamp + 253805286
    rows: list[Row] = []
    change: Row = {}
    if fault == "unknown":
        change["view"] = dict(frame(stamp), pipeline_valid=False)
    elif fault == "disconnect":
        change["observer"] = False
    elif fault == "order":
        rows = [frame(stamp), frame(stamp + 1)]
    elif fault == "early":
        rows = [frame(stamp + 70000000, 80)]
    elif fault == "clock":
        rows = [frame(now + 1)]
    elif fault == "corrupt":
        rows = [
            dict(frame(stamp + 50000000), pipeline_valid=False),
            frame(stamp + 100000000),
        ]
    elif fault == "missing":
        change["camera_progress_ns"] = 0
    event: Row = step(d, rows, now, **change)
    if fault == "early":
        assert event["withdraw"] == "Unexpected early return"
    else:
        assert event == {"index": 2} and not d.before and not d.points
    assert not d.laps


@pytest.mark.parametrize("phase", ["bracket", "entry", "braking", "freeze", "occluded"])
def test_missing_return(phase: str) -> None:
    d: Operation = drive_at(2 if phase == "bracket" else 3)
    rows: list[Row] = [
        frame(NOW - 200000000, 96),
        frame(NOW - 135000000),
        frame(NOW - 70000000, 30),
    ]
    if phase == "entry":
        d.last_frame = NOW - 500000000
        rows = [frame(NOW - 130000000, 96)]
    elif phase == "freeze":
        rows = [frame(NOW - STALL_NS)]
        d.parking = True
    elif phase == "occluded":
        d.parking = True
        rows = [frame(NOW - 90000000)]
    event: Row = step(d, rows)
    assert event == {"index": d.index} and not d.laps and d.before is None


@pytest.mark.parametrize("delay", [0, 253805286, 410000000])
def test_crossing_is_historical(delay: int) -> None:
    d: Operation = drive_at(2)
    event: Row = step(d, [frame(NOW - 70000000, 70), frame(NOW, 30)], NOW + delay)
    hit: Row = event["crossing"]
    assert NOW - 70000000 < hit["ns"] < NOW
    assert d.progress == hit["bounds_ns"][0] < NOW - 70000000
    assert not d.laps
    deadline: int = d.progress + 26 * NS
    assert (
        step(d, [frame(deadline)], deadline)["withdraw"]
        == "Progress or exposure deadline"
    )


def test_backlog_cannot_create_crossing_time() -> None:
    d: Operation = drive_at(2)
    d.enter = d.progress = NOW - 10 * NS
    rows: list[Row] = [frame(NOW - 70000000, 70), frame(NOW, 30)]
    assert step(d, rows, NOW + 300000000)["withdraw"] == "Ambiguous early passage"
    d = drive_at(2)
    rows = [frame(NOW - 300000000, 70), frame(NOW, 30)]
    assert step(d, rows) == {"index": 2} and not d.before
    d = drive_at(2)
    d.last_frame = NOW - 300000000
    assert step(d, [frame(NOW)]) == {"index": 2}


def test_brake_room_on_silent_ticks() -> None:
    d: Operation = drive_at(3)
    d.policy = PROFILE["policy"]
    rows: list[Row] = [
        frame(NOW - 200000000, 160),
        frame(NOW - 100000000, 135),
        frame(NOW, 110),
    ]
    result: Row = step(d, rows, NOW + 100000000)
    assert result["prediction"]["remaining_mm"] > 0 and result["index"] == 3
    event: Row = step(d, [], NOW + 175000000)
    assert event == {"index": 3}
    assert step(d, [], NOW + NS, observer=False, view={}) == {"index": 3}
    assert not d.points and not d.parking
    d = drive_at(3)
    d.policy = PROFILE["policy"]
    assert step(d, rows, NOW + 175000000)["withdraw"] == "Late approach"
    # A slower approach has room even with a longer delivery delay
    d = drive_at(3)
    d.policy = PROFILE["policy"]
    rows = [frame(NOW - 200000000, 130), frame(NOW - 100000000, 120), frame(NOW, 110)]
    assert step(d, rows, NOW + 300000000)["prediction"]["remaining_mm"] > 0


def test_queued_approach_and_brake() -> None:
    d: Operation = drive_at(3)
    d.policy = PROFILE["policy"]
    rows: list[Row] = [
        frame(NOW - 200000000, 152),
        frame(NOW - 100000000, 127),
        frame(NOW, 102),
    ]
    event: Row = step(d, rows, NOW + 100000000)
    assert event["requested"] == 0 and event["prediction"]["ns"] == NOW
    assert event["prediction"]["remaining_mm"] > 0
    d = drive_at(3)
    d.policy = PROFILE["policy"]
    assert step(d, [*rows, frame(NOW + 65000000)], NOW + 100000000) == {"index": 3}
    assert not d.parking


def test_departure_decision_uses_motion_support() -> None:
    for delay in (100000000, 320000000):
        d: Operation = drive_at(1)
        d.policy = PROFILE["policy"]
        d.enter = d.progress = d.power_start = NOW - 400000000
        d.origin = 90
        rows: list[Row] = [
            frame(NOW - 130000000, 83),
            frame(NOW - 65000000, 80),
            frame(NOW, 76),
        ]
        event: Row = step(d, rows, NOW + delay)
        assert ("motion" in event) == (delay == 100000000)
        if "motion" not in event:
            assert step(d, [], NOW + 500000000, observer=False) == {"index": 1}
            assert (
                step(d, [], NOW + 600000000, observer=False)["withdraw"]
                == "Progress or exposure deadline"
            )


def test_damaged_camera_datagram() -> None:
    service: StationService = object.__new__(StationService)
    service.stream = Progress()
    service.info = Progress()
    assert service.stream.observe(NOW - 100000000, NOW)
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        service.camera = rx
        rx.setblocking(False)
        tx.send(b"{")
        assert service.views()[0]["kind"] == "camera_fault"
        assert not service.stream.caught_up
        assert send(tx, {"kind": "info", "source": NOW, "value": [False]})
        assert service.views(late=True)[0]["pipeline_valid"] is False
        assert not service.info.caught_up


def test_outage_between_bracket_endpoints() -> None:
    d: Operation = drive_at(2)
    assert step(d, [frame(NOW, 70)]) == {"index": 2}
    assert d.before
    fault: Row = {"kind": "camera_fault", "pipeline_valid": False, "ns": NOW + 10000000}
    assert step(d, [fault], NOW + 20000000, view=frame(NOW, 70)) == {"index": 2}
    assert step(d, [frame(NOW + 65000000, 30)], NOW + 90000000) == {"index": 2}
    assert not d.before and not d.anchor and d.progress == NS


def test_camera_outage_at_hold() -> None:
    d: Operation = drive_at(2)
    d.legs[2] = {"kind": "hold", "budget_s": 3, "hold_s": 1.5}
    d.enter = d.progress = NOW
    assert step(d, [], NOW + NS, view={}, observer=False) == {"index": 2}
    assert step(d, [], NOW + 2 * NS, view={}, observer=False)["requested"] == 45


@pytest.mark.parametrize(
    "case", ["recorded", "clear", "invalid", "twice", "gap", "skipped", "other", "lost"]
)
def test_cruise_occupied_crossing(case: str) -> None:
    # Session 1798104226344042671. Neither the missing rear nor an
    # unregistered image supplies a position or resets the progress clock.
    d: Operation = drive_at(2)
    d.policy = PROFILE["policy"]
    d.drive = {"seconds": 0, "pwm": 48}
    d.legs[2] = {"kind": "cruise", "budget_s": 26}
    a: Row = dict(frame(NOW, 103.13468872365864), sequence=174731)
    b: Row = dict(
        frame(NOW + 66655760), sequence=174732, clear=False, quality="missing"
    )
    c: Row = dict(frame(NOW + 133309149, 19.51298581729789), sequence=174733)
    if case == "clear":
        b["clear"] = True
    elif case == "invalid":
        b["pipeline_valid"] = False
    elif case == "gap":
        c["ns"] = NOW + 200000001
    elif case == "skipped":
        c["sequence"] += 1
    elif case == "other":
        d.drive = {}
    assert step(d, [a]) == {"index": 2}
    assert step(d, [b], b["ns"]) == {"index": 2}
    if case == "twice":
        assert step(
            d, [dict(b, ns=NOW + 100000000, sequence=174733)], NOW + 100000000
        ) == {"index": 2}
        c["sequence"] += 1
    elif case == "lost":
        assert step(d, [], NOW + 100000000, observer=False) == {"index": 2}
    assert d.progress == NS and not d.laps and not d.points
    event: Row = step(d, [c], c["ns"] + 135558630)
    assert not d.laps and not d.before and d.occupied_gap is None
    if case == "recorded":
        hit: Row = event["crossing"]
        assert hit["occupied_without_fix"] == 174732
        assert [x[0] for x in hit["samples"]] == [NOW, c["ns"]]
        assert d.progress == hit["bounds_ns"][0] < NOW
        assert hit["bounds_ns"][1] > c["ns"]
    else:
        assert event == {"index": 2} and d.progress == NS and not d.anchor
