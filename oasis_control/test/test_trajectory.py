# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Run the actual resident decision path without any equipment."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import trajectory
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import preview
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation

from .test_station_delivery import frame


SPEC: Row = {
    "seed": 12,
    "end": "park",
    "steps": [
        {"op": "hold", "pwm": 63, "ms": 550},
        {"op": "stairs", "levels": [75, 89, 102, 89], "ms": 700},
    ],
}


@pytest.fixture
def root(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    (tmp_path / "equipment.json").write_text(
        json.dumps({"equipment": cruise.PROFILE["equipment"]})
    )
    monkeypatch.setattr(cruise, "check_files", Mock())
    return tmp_path


def make(root: Path, spec: Row) -> Row:
    return cruise.itinerary(root, cruise.program_key(root, spec))


def tick(
    d: Operation, t: int, x: float | None = None, *, clock: int = 0, **extra: Any
) -> Row:
    f: Row = frame(t, x)
    state: Row = {
        "phase": "run",
        "index": d.command_index(),
        "pwm": d.route[d.index],
        "programmed": d.route[d.index],
        "confirmed_ns": d.changed + 1 if d.index else NS,
        "zero_ns": t,
        "estop": False,
        "fault": "",
        "inputs": [f],
        "view": f,
        "camera_progress_ns": t,
        "observer": True,
    }
    return d.step({**state, **extra}, t, clock or t + NS)


def launch(root: Path, spec: Row = SPEC) -> Operation:
    d: Operation = Operation(make(root, spec))
    for i in range(11):
        assert "withdraw" not in tick(d, NS + i * 100000000, 60)
    assert d.index == 1
    for j, x in enumerate((59, 54, 42), 1):
        e: Row = tick(d, 2 * NS + j * 60000000, x)
        assert "withdraw" not in e
    assert d.index == 2
    return d


def test_validation(root: Path) -> None:
    steps: list[Row] = [
        *SPEC["steps"],
        {"op": "ramp", "to": 77, "n": 3, "ms": 800},
        {"op": "prbs", "n": 6, "levels": [89, 94], "ms": 990},
        {"op": "random", "n": 10, "levels": [90, 94, 98], "ms": 480},
    ]
    spec: Row = dict(SPEC, steps=steps)
    request: Row = make(root, spec)
    assert request == make(root, spec) and request != make(root, dict(spec, seed=13))
    assert trajectory.decode(trajectory.encode(spec)) == trajectory.expand(spec)
    assert [x[0] for x in trajectory.expand(spec)[2][5:8]] == [85, 81, 77]
    change: Row
    for change in (
        {"seed": True},
        {"end": "repeat"},
        {"steps": []},
        {"unknown": 1},
    ):
        with pytest.raises(ValueError):
            make(root, {**spec, **change})
    for invalid in (
        {"op": "wrong"},
        {"ms": True},
        {"ms": 399},
        {"until_mm": 70},
        {"pwm": 0},
        {"pwm": 119},
        {"pwm": 94.0},
        {"pwm": -90},
    ):
        with pytest.raises(ValueError):
            make(root, dict(spec, steps=[{**steps[0], **invalid}]))
    with pytest.raises(ValueError):
        make(
            root,
            dict(spec, steps=[{"op": "stairs", "levels": [106, 102] * 30, "ms": 500}]),
        )
    with pytest.raises(ValueError):
        cruise.itinerary(root, request["operation"] + "0")


def test_steady_timing(root: Path) -> None:
    d: Operation = launch(root)
    t: int = d.departed_ns
    assert d.command_index() == 1
    assert tick(d, t + 560000000, clock=t + NS + 540000000)["index"] == 1
    e: Row = tick(d, t + 580000000)
    assert e["requested"] == 75 and e["due_mono_ns"] == t + NS + 1250000000
    assert tick(d, t + 1250000000)["requested"] == 89
    assert d.progress == t
    assert "late" in tick(d, t + 2050000000)["withdraw"]
    with pytest.raises(ValueError):
        tick(d, t + 2100000000)


def test_protection(root: Path) -> None:
    for bad in (
        {"estop": True},
        {"fault": "alarm"},
        {"confirmed_ns": 0},
        {"programmed": 114},
        {"clock": 1},
        {"index": 7},
    ):
        d: Operation = launch(root)
        assert "withdraw" in tick(d, d.departed_ns + 550000000, **bad)
    d = launch(root)
    for i in range(15):
        stamp: int = d.departed_ns + (i + 1) * 33000000
        event: Row = tick(
            d,
            stamp,
            inputs=[
                {
                    "ns": stamp,
                    "kind": "raw",
                    "irms": IRMS,
                    "values": [0, 0, 0.12, 0.1, 0.1, 0.1],
                }
            ],
        )
    assert event["withdraw"] == "Sustained current"


def test_position_coast(root: Path) -> None:
    spec: Row = dict(
        SPEC,
        end="coast",
        steps=[
            dict(SPEC["steps"][0], until_mm=55),
            {"op": "step", "pwm": 75, "ms": 700},
        ],
    )
    d: Operation = launch(root, spec)
    t: int = d.departed_ns
    assert tick(d, t + 550000000)["index"] == 1
    assert tick(d, t + 20 * NS, 75)["index"] == 1
    event: Row = tick(d, t + 20 * NS + 70000000, 49)
    assert "crossing" in event and event["requested"] == 75
    assert (
        tick(d, t + 20 * NS + 770000000)["requested"] == 0 and d.coasting and d.terminal
    )
    d = launch(root, spec)
    assert tick(d, t + 550000000)["index"] == 1
    assert "withdraw" in tick(d, t + 55 * NS)


def test_park_and_owner(root: Path) -> None:
    spec: Row = dict(
        SPEC,
        steps=[
            SPEC["steps"][0],
            {"op": "step", "pwm": 118, "ms": 1800},
            {"op": "step", "pwm": 98, "ms": 420},
        ],
    )
    d: Operation = launch(root, spec)
    t: int = d.departed_ns
    assert tick(d, t + 550000000)["requested"] == 118
    assert tick(d, t + 2 * NS, return_requested=True)["index"] == 2
    tick(d, t + 16 * NS, 65, return_requested=True)
    e: Row = tick(d, t + 16 * NS + 60000000, 29, return_requested=True)
    assert e["requested"] == 114
    plan: Row = preview(
        make(root, spec), json.loads((root / "equipment.json").read_bytes())
    )
    assert not plan["issues"]
    seq: Sequence = Sequence(plan, 1.0, index=2, issued=1.1)
    evidence: Evidence = Evidence({}, confirmed=1)
    with pytest.raises(ValueError):
        seq.event(1.11, evidence, {"index": len(plan["commands"]) - 2})
    assert seq.event(1.11, evidence, e) is not None and seq.index == e["index"]


def test_rejected_parking_fit_is_retained(root: Path) -> None:
    d = launch(root)
    t = d.departed_ns
    tick(d, t + 16 * NS, 65, return_requested=True)
    tick(d, t + 16 * NS + 60000000, 29, return_requested=True)
    t += 35 * NS
    first: Row = frame(t, 94)
    last: Row = frame(t + 67000000, 78)
    e = tick(d, t + 241000000, inputs=[first, last], view=last)
    assert e["withdraw"] == "Late approach"
    assert e["prediction"]["ns"] == last["ns"]
    assert e["prediction"]["remaining_mm"] < 0
    assert "requested" not in e
    assert e["decision_mono_ns"] == t + 1241000000


def test_coast_origin(root: Path) -> None:
    from oasis_control.cli.train import check_program

    q: Row = make(root, dict(SPEC, end="coast"))
    state: Row = {"view": {"rear_m": 0.00475}, "plan": {}}
    check_program(state, q)
    with pytest.raises(ValueError):
        check_program(state, make(root, SPEC))
    d: Operation = Operation(q)
    for i in range(11):
        tick(d, NS + i * 100000000, 4.75)
    assert d.index == 1 and not d.acquiring
    for j, x in enumerate((4.1, 0, -12), 1):
        tick(d, 2 * NS + j * 60000000, x)
    assert d.index == 2
    for rear in (-1.0, None, 101.0):
        d = Operation(q)
        for i in range(11):
            tick(d, NS + i * 100000000, rear)
        assert not d.index
    d = Operation(q)
    for i in range(11):
        tick(d, NS + i * 100000000, 4.75)
    assert "withdraw" in tick(d, 3 * NS, None)


def test_program_requires_direct_crossing(root: Path) -> None:
    """A cruise-only exception must never trigger the next programmed count."""
    spec: Row = dict(
        SPEC,
        end="coast",
        steps=[
            dict(SPEC["steps"][0], until_mm=40),
            {"op": "step", "pwm": 75, "ms": 700},
        ],
    )
    d: Operation = launch(root, spec)
    t: int = d.departed_ns + 20 * NS
    assert tick(d, d.departed_ns + 550000000)["index"] == 1
    rows: list[Row] = [
        dict(frame(t, 75), sequence=1),
        dict(frame(t + 66000000), sequence=2, clear=False, quality="missing"),
        dict(frame(t + 132000000, 24), sequence=3),
    ]
    for row in rows:
        event: Row = tick(d, row["ns"], inputs=[row], view=row)
        assert "requested" not in event and "crossing" not in event
    assert d.progress == d.departed_ns
