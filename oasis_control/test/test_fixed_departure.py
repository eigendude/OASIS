# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One confirmed timer and the resident's actual exposure history per decision."""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli.attend import drive_status
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.regulation import CIRCUIT
from oasis_control.train.track import JOINTS

from .test_global_program import event
from .test_station_delivery import frame
from .test_station_delivery import step


MS: int = NS // 1000


@pytest.fixture
def route(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Row:
    (tmp_path / "equipment.json").write_text(json.dumps({}))
    monkeypatch.setattr(cruise, "check_files", Mock())
    return cruise.itinerary(tmp_path, "drive-118-0-1")


def exposure(t: int, camera: int, x: float) -> str:
    # The tracker can have lost its initial winding long before this drive
    return event(t, camera, x % CIRCUIT).replace(" 1 stripe", " 0 stripe")


def state(d: departure.Direct, t: int, x: float, speed: float = 0) -> Row:
    return {
        "direct": d.snapshot(t, modulo=True),
        "fused": {
            "ns": t,
            "observed_ns": t,
            "track_receipt_ns": t,
            "status_receipt_ns": t,
            "state": "recent",
            "position_m": x % CIRCUIT,
            "velocity_mps": speed,
            "cameras": 2,
            "covariance": [0.0004, 0, 0, 0.003],
        },
    }


def origin(
    route: Row, x: float, rear: float | None = None, clear: bool = True
) -> tuple[Operation, departure.Direct]:
    op: Operation = Operation(route)
    d: departure.Direct = departure.Direct()
    d.single = True
    d.until = 10 * NS
    for i in range(11):
        t: int = NS + 100 * i * MS
        d.receive(exposure(t, 2, x), t, i, b"exact")
        result: Row = step(
            op,
            [dict(frame(t, rear), clear=clear)],
            t,
            confirmed_ns=NS,
            zero_ns=t,
            tap_v=[0, 0],
            volts=0,
            duty=0,
            **state(d, t, x),
        )
        assert result["index"] == int(i == 10)
    assert result["requested"] == 63
    assert result["global_origin"]["rear_m"] == pytest.approx(x)
    assert d.snapshot(t)["views"] == []
    return op, d


def depart(op: Operation, d: departure.Direct, x: float, park: bool = False) -> Row:
    start: int = op.enter
    for j in range(1, 4):
        t: int = start + 100 * j * MS
        pos: float = x + j * 0.02
        d.receive(exposure(t, 2, pos), t, 10 + j, b"exact")
        result: Row = step(
            op,
            [frame(t)],
            t,
            confirmed_ns=start + 70 * MS,
            return_requested=park,
            **state(d, t, pos, 0.2),
        )
        if j < 3:
            assert result["index"] == 1 and "motion" not in result
    assert result["motion"][0] == t
    assert result["travel"]["measured"][0]["advance_m"] == pytest.approx(0.04)
    return result


@pytest.mark.parametrize(
    "x", [JOINTS[j] / 1000 for j in (4, 35, 59)] + [CIRCUIT - 0.035, 0.003]
)
@pytest.mark.parametrize("rear,clear", [(None, True), (None, False), (5, False)])
def test_from_rest(route: Row, x: float, rear: float | None, clear: bool) -> None:
    op, d = origin(route, x, rear, clear)
    assert depart(op, d, x)["requested"] == 68
    assert op.travel is None and not op.last_passage
    assert op.departed_ns == 2300 * MS
    # Loss of the opt-in stream cannot become a circulation interlock
    for expected in route["route"][3:15]:
        now: int = op.enter + 400 * MS
        assert (
            step(op, [frame(now)], now, confirmed_ns=now - 300 * MS)["requested"]
            == expected
        )
    assert op.route[op.index] == 118 and op.progress == op.departed_ns
    assert not op.anchor and not op.laps


@pytest.mark.parametrize(
    "case",
    [
        "no_origin",
        "hot",
        "missing",
        "stale",
        "handoff",
        "still",
        "outlier",
        "bias",
        "gap",
        "changed",
        "reverse",
        "stop",
        "timer",
        "power",
        "park",
    ],
)
def test_no_acquisition(route: Row, case: str) -> None:
    x: float = 7.5
    if case in ("no_origin", "hot"):
        op: Operation = Operation(route)
        for i in range(41):
            t: int = NS + 100 * i * MS
            result: Row = step(
                op,
                [frame(t)],
                t,
                zero_ns=t,
                confirmed_ns=NS,
                tap_v=[0, 0],
                volts=int(case == "hot"),
                duty=0,
            )
            assert not result.get("requested")
        assert "deadline" in result["withdraw"]
        assert ("zero" if case == "hot" else "fused") in result["withdraw"]
        return
    op, d = origin(route, x)
    if case == "park":
        assert depart(op, d, x, True)["requested"] == 63
        assert op.legs[op.index]["kind"] == "park"
        return
    for i in range(1, 26):
        t = 2 * NS + 40 * i * MS
        bit: int = 16 if case == "handoff" and i > 2 else 2
        offset: float = 0.035 if bit == 16 or (case == "outlier" and i == 4) else 0
        if case not in ("missing", "stale") and (case != "gap" or i % 6 == 0):
            line: str = exposure(t, bit, x + offset)
            if case == "bias":
                line = line.rsplit(" ", 2)[0] + f" {-min(i * 0.006, 0.04)} 0"
            d.receive(line, t, i, b"other" if case == "changed" else b"exact")
        data: Row = state(d, t, x + offset, -0.25 if case == "reverse" else 0.1)
        if case == "missing":
            data["direct"] = {}
        rows: list[Row] = [frame(t)]
        if case == "power":
            rows.append(
                {"kind": "raw", "ns": t, "irms": IRMS, "values": [0, 0, 0.1, 0.1, 0, 0]}
            )
        result = step(
            op,
            rows,
            t,
            estop=case == "stop",
            programmed=118 if case == "timer" else 63,
            **data,
        )
        assert not result.get("requested") and not result.get("motion")
        if op.terminal:
            break
    assert op.terminal and op.index == 1 and "withdraw" in result
    assert {
        "changed": "publisher",
        "power": "Sustained current",
        "stop": "Lost owner",
        "timer": "Timer conflict",
        "reverse": "reverse",
    }.get(case, "deadline") in result["withdraw"]
    with pytest.raises(ValueError, match="Terminal"):
        op.step({}, t + MS)


def test_delivery(route: Row) -> None:
    op, d = origin(route, 1.0)
    # Delayed exposures in reverse order, with the earliest before confirmation
    for j in (3, 2, 1, 0, 2):
        stamp: int = 2 * NS + 60 * j * MS
        d.receive(exposure(stamp, 16, 1 + j * 0.015), 2200 * MS, j, b"exact")
    for ms in (2200, 2250):
        now: int = ms * MS
        assert (
            step(
                op,
                [frame(now)],
                now,
                confirmed_ns=2100 * MS,
                **state(d, now, 1.045, 0.25),
            )["index"]
            == 1
        )
    d.receive(exposure(2240 * MS, 16, 1.06), 2300 * MS, 4, b"exact")
    moved: Row = step(
        op,
        [frame(2300 * MS)],
        2300 * MS,
        confirmed_ns=2100 * MS,
        **state(d, 2300 * MS, 1.06, 0.25),
    )
    assert moved["requested"] == 68 and moved["motion"][0] == 2240 * MS


def test_recorded_hallway(route: Row) -> None:
    # Program A, a81144, optical.jsonl.gz. Exposure, publication and Mac
    # receipt in ns relative to first confirmed 63, sequence, raw peak,
    # shared scale, correction and sensitivity in metres. Synthetic fused
    # support and zero hold isolate the recorded Hallway displacement.
    fixes: list[tuple[int, int, int, int, float, float, float, float]] = [
        (
            58133344,
            95142219,
            106248000,
            80593,
            0.148,
            0.00717643829398712,
            -0.0232500936844344,
            0.00430023079153218,
        ),
        (
            191741393,
            233148833,
            240921000,
            80605,
            0.162,
            0.00714601093891747,
            -0.0279224546422477,
            0.00556031984988776,
        ),
        (
            257922551,
            293477592,
            303531000,
            80612,
            0.182,
            0.00712849426237838,
            -0.0414092444984785,
            0.00924369333279621,
        ),
        (
            324987171,
            368147018,
            378386000,
            80618,
            0.194,
            0.00713200701067332,
            -0.0424262280260635,
            0.0100260516635733,
        ),
        (
            391468636,
            433253257,
            442392000,
            80624,
            0.204,
            0.00714149013128983,
            -0.046423110833638,
            0.0113135262187408,
        ),
        (
            457989243,
            493120281,
            500534000,
            80630,
            0.224,
            0.00724685692282186,
            -0.050629876851661,
            0.0131243056352688,
        ),
    ]
    op, d = origin(route, 0.171)
    confirmed: int = 2070 * MS
    for stamp, pub, received, seq, x, shared, bias, extra in fixes:
        now: int = confirmed + received
        line: str = (
            f"{confirmed + stamp} 2 0 0 0 {confirmed + pub} 1 {x} .032 1 {shared} 1 0 0 0 0 0 0 0 0 0 0 0 .001 0 0 0 1 stripe 0 0 {bias} {extra}"
        )
        d.receive(line, now, seq, b"exact")
        result: Row = step(
            op,
            [frame(now)],
            now,
            confirmed_ns=confirmed,
            **state(d, now, x - bias, 0.25),
        )
        assert result["index"] == (2 if seq == 80630 else 1)
    assert result["requested"] == 68 and result["motion"][0] == confirmed + 457989243


@pytest.mark.parametrize(
    "case",
    ["pickup", "park", "operator", "B", "lost", "ramp", "partial", "early", "progress"],
)
def test_ramp(route: Row, case: str) -> None:
    op, d = origin(route, 7.5)
    depart(op, d, 7.5)
    if case in ("park", "operator", "B", "lost"):
        result: Row = step(
            op,
            [],
            op.enter + 100 * MS,
            return_requested=case == "park",
            estop=case == "B",
            phase="idle" if case == "operator" else "run",
            fault="trip" if case == "lost" else "",
        )
        if case == "park":
            assert result["requested"] == 63 and op.legs[op.index]["kind"] == "park"
        else:
            assert result["withdraw"] == "Lost owner"
        return
    if case == "pickup":
        for i in range(1, 26):
            now: int = op.departed_ns + 40 * i * MS
            result = step(
                op,
                [
                    {
                        "kind": "raw",
                        "ns": now,
                        "irms": IRMS,
                        "values": [0, 0, 0.04, 0.04, -0.17, 0],
                    }
                ],
                now,
            )
            if op.terminal:
                break
        assert (
            result["withdraw"] == "Sustained signed power" and op.route[op.index] > 68
        )
        return
    # Straddle a PWM transition or arrive just after settling at cruise
    first: int = op.departed_ns + (9900 if case == "partial" else 2100) * MS
    for j in range(1, 420):
        now = op.departed_ns + j * 100 * MS
        at: int = (now - first) // MS
        pos: float | None = {
            -100: 65,
            0: 25,
            13900: 65,
            14000: 25,
            27900: 65,
            28000: 25,
        }.get(at)
        if case == "early" and at == 9000:
            pos = 65
        if case == "progress" and at > 0:
            pos = None
        result = step(op, [frame(now, pos)], now, confirmed_ns=op.enter + 70 * MS)
        if op.terminal:
            assert case in ("early", "progress")
            assert ("early" if case == "early" else "deadline") in result["withdraw"]
            if case == "progress":
                assert now - 100 * MS < op.last_passage + 26 * NS <= now
            return
        if at == 0:
            assert "crossing" in result and not op.laps
            assert bool(op.anchor) == (case == "partial")
        if result.get("lap"):
            assert op.laps == 1 and op.route[op.index] == 114
            assert at == (14000 if case == "partial" else 28000)
            return
    pytest.fail("No supported lap or withdrawal")


def test_display(route: Row) -> None:
    preview: Row = dict(route["drive"], route=route["route"], requested_voltage_v=5.5)
    text: str = drive_status(
        {
            "phase": "run",
            "leg": "hold",
            "pwm": 68,
            "programmed": 68,
            "confirmed_ns": NS,
            "index": 2,
            "volts": 3.1,
            "departure_cameras": [16],
            "motion": [NS, 30],
            "travel": {"measured": [{"camera": 16, "advance_m": 0.03}]},
            "optical": {
                "joint": 59,
                "position_m": 7.5,
                "state": "recent",
                "age_ns": 90 * MS,
            },
        },
        preview,
    )
    for field in (
        "Accelerating",
        "5.5 V",
        "PWM 118",
        "confirmed PWM 68",
        "3.100 V",
        "step 1/13",
        "J59",
        "30 mm on Desk",
    ):
        assert field in text


def test_uncertain_origin_between_desk_exposures(route: Row) -> None:
    op: Operation = Operation(route)
    d: departure.Direct = departure.Direct()
    d.single = True
    d.until = 10 * NS
    for i in range(41):
        t: int = NS + 100 * i * MS
        d.receive(exposure(t, 16, 1.356), t, i, b"exact")
        data: Row = state(d, t, 1.322, -0.047)
        data["fused"]["covariance"][0] = 0.055**2
        if i % 2:
            data["direct"]["views"] = []
        result: Row = step(
            op,
            [frame(t)],
            t,
            zero_ns=t,
            confirmed_ns=NS,
            tap_v=[0, 0],
            volts=0,
            duty=0,
            **data,
        )
        assert not result.get("requested")
    assert "position σ 55.0 mm exceeds 45 mm" in result["withdraw"]
    assert op.index == 0 and op.terminal
    data["fused"]["covariance"][0] = departure.AGREEMENT**2
    assert departure.origin(data, t, attended=True)["joint"] == 10
    data["fused"]["velocity_mps"] = -0.061
    with pytest.raises(ValueError, match="speed"):
        departure.origin(data, t, attended=True)


@pytest.mark.parametrize("phase", ["withdrawal", "idle"])
@pytest.mark.parametrize("timer", [118, 0, None])
def test_stop_display(route: Row, phase: str, timer: int | None) -> None:
    preview: Row = dict(route["drive"], route=route["route"], requested_voltage_v=5.5)
    live: Row = {
        "phase": phase,
        "leg": "hold",
        "index": 14,
        "pwm": 0,
        "programmed": timer,
        "zero_ns": 2 * NS if phase == "idle" else 0,
        "confirmed_ns": NS,
        "observed_pwm": 118,
        "waiting": "Awaiting firmware confirmation at PWM 63",
        "motion": [NS, 28],
    }
    for line in (drive_status(live, preview), drive_status(live)):
        assert "timer PWM 118" not in line or timer == 118
        assert "confirmed PWM" not in line and "300 ms" not in line
        assert "step " not in line and "Awaiting firmware" not in line
        assert "forward" not in line and "movement confirmed" not in line
        assert "PWM None" not in line
    assert (
        f"timer PWM {timer}" if timer is not None else "timer unavailable"
    ) in drive_status(live, preview)
