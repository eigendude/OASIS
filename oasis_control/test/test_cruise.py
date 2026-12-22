# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise the resident wire path, program, deadlines and isolated writer."""

from __future__ import annotations

import json
import shlex
import sys
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import resident
from oasis_control.cli import train
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import cruise
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import preview
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation

from .test_departure_handoff import REQUEST
from .test_experiment import EQUIPMENT
from .test_experiment import batch
from .test_station_delivery import frame
from .test_station_delivery import step


@pytest.fixture
def installation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    root: Path = tmp_path / "motor01"
    root.mkdir()
    (root / "equipment.json").write_text(json.dumps(EQUIPMENT))
    profile: Row = dict(
        REQUEST, policy=dict(REQUEST["policy"], min_lap_s=10, plane_mm=40)
    )
    profile["legs"] = [*REQUEST["legs"][:2], {"kind": "park", "budget_s": 55}]
    monkeypatch.setattr(cruise, "PROFILE", profile)
    q: Path = root / "cruise.json"
    q.write_text(
        json.dumps(
            {
                "template": cruise.TEMPLATE,
                "configuration_evidence": "mock",
                "duration_evidence": "mock",
                "max_s": 540,
                "continuous_s": 350,
                "pwm": list(cruise.VOLTS),
                "budget_s": 700,
            }
        )
    )
    q.chmod(0o400)
    return root


def test_calibration(installation: Path) -> None:
    key: str = cruise.select(installation, None, 5.5, None, None)
    assert key == "drive-118-0-0"
    for n, v in cruise.VOLTS.items():
        r: Row = cruise.itinerary(
            installation, cruise.select(installation, None, v, None, 10)
        )
        assert r["drive"]["expected_rail_v"] == v
        assert not preview(r, EQUIPMENT)["issues"]
        d: Operation = Operation(r)
        assert d.route.count(n) == 1
        assert d.route[d.route.index(n) :] == (
            [118, 114, 89, 63, 0] if n == 118 else [n, 63, 0]
        )
        assert sum(x["kind"] == "cruise" for x in d.legs) == 1
        assert d.legs[d.route.index(n)]["count"] == 10
        assert d.route[: d.route.index(n)] == sorted(d.route[: d.route.index(n)])
    for bad in (
        "drive-119-0-0",
        "drive-126-0-0",
        "drive-118-1-1",
        "drive-118-400-0",
        "drive-118-0-40",
    ):
        with pytest.raises(ValueError):
            cruise.itinerary(installation, bad)
    for voltage in (float("nan"), float("inf"), -1.0, 5.9):
        with pytest.raises(ValueError):
            cruise.select(installation, None, voltage, None, None)
    req: Row = cruise.itinerary(installation, key)
    assert cruise.exposure(installation, req) == 700
    (installation / "17").mkdir()
    (installation / "17/reservation.interrupted.json").write_text(
        '{"session":17,"reserved_s":355}'
    )
    with pytest.raises(ValueError, match="Insufficient"):
        cruise.exposure(installation, req)
    (installation / "cruise.json").unlink()
    with pytest.raises(ValueError, match="Changed"):
        cruise.exposure(installation, req)
    req = cruise.itinerary(installation, key)
    assert cruise.exposure(installation, req) == cruise.BOOKING_LIMIT - 355


def test_continuous(installation: Path) -> None:
    (installation / "cruise.json").unlink()
    req: Row = cruise.itinerary(installation, "drive-118-0-0")
    assert req["seconds"] == 3420 and req["drive"]["continuous_s"] is None
    assert not preview(req, EQUIPMENT)["issues"]
    assert cruise.exposure(installation, req) == cruise.BOOKING_LIMIT
    with pytest.raises(ValueError):
        preview({k: v for k, v in req.items() if k != "drive"}, EQUIPMENT)
    d: Operation = Operation(req)
    d.start = d.enter = d.progress = NS
    d.index = d.route.index(118)
    assert d.legs[d.index] == {"kind": "cruise", "budget_s": 26}
    state: Row = {"lap_count": 0}
    for i in range(1, 135 * 101 + 1):
        now: int = NS + i * NS // 10
        at: int = i % 135
        result: Row = step(
            d,
            [frame(now, 65 if at == 134 else 26 if not at else None)],
            now,
            return_requested=i == 135 * 101,
        )
        assert "withdraw" not in result
        if "lap" in result:
            cruise.record_lap(state, result["lap"])
        if i < 135 * 101:
            assert d.route[d.index] == 118
    assert d.route[d.index] == 114
    assert state["lap_count"] == 100 and len(state["laps"]) == 1
    assert state["speed_m_s"] == pytest.approx(cruise.CIRCUIT_M / 13.5)
    for ticks, n in ((140, 89), (200, 63)):
        for j in range(1, ticks + 1):
            now += NS // 10
            result = step(
                d,
                [frame(now, 65 if j == ticks - 1 else 26 if j == ticks else None)],
                now,
                return_requested=True,
            )
            assert "withdraw" not in result
        assert d.route[d.index] == n


def test_duty(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("OASIS_TRAIN_ROUTES", raising=False)
    (installation / "cruise.json").unlink()
    req: Row = cruise.itinerary(installation, "drive-118-0-0")
    assert req["drive"]["endurance"] == "unknown"
    assert not (installation / "plans").exists()
    assert train.lookup(installation, "drive-118-0-0") == cruise.digest(req)
    assert req["drive"]["seconds"] == req["drive"]["laps"] == 0
    assert req["stops"]["rail_v"] == 5.7
    pending: Path = installation / "operation.pending"
    pending.touch()
    with pytest.raises(RuntimeError, match="previous operation"):
        train.lookup(installation, "drive-118-0-0")
    pending.unlink()
    plan: Row = preview(req, EQUIPMENT)
    assert plan["commands"][req["route"].index(118)]["pwm"] == 118
    f: Path = installation / "equipment.json"
    f.write_text(json.dumps(dict(EQUIPMENT, changed=True)))
    with pytest.raises(RuntimeError, match="changed installation"):
        cruise.itinerary(installation, "drive-118-0-0")
    f.write_text(json.dumps(EQUIPMENT))
    duty: Row = {
        "pwm": [118],
        "configuration": "mock",
        "motor": "mock",
        "contacts": "mock",
    }
    addendum: Path = installation / "cruise.json"
    load: Row = {"template": cruise.TEMPLATE, "traction_duty": duty}
    duty.update(motor_s=1200, contacts_s=1500)
    addendum.write_text(json.dumps(load))
    with pytest.raises(ValueError, match="writable"):
        cruise.limits(installation)
    addendum.chmod(0o400)
    assert cruise.itinerary(installation, "drive-118-1000-0")["seconds"] == 1200
    with pytest.raises(ValueError, match="Noncanonical"):
        cruise.itinerary(installation, "drive-114-0-0")
    with pytest.raises(ValueError, match="Insufficient"):
        cruise.itinerary(installation, "drive-118-1199-0")
    duty["contacts_s"] = True
    addendum.unlink()
    addendum.write_text(json.dumps(load))
    addendum.chmod(0o400)
    with pytest.raises(ValueError, match="rating"):
        cruise.limits(installation)


@pytest.mark.parametrize("mode", ["park", "laps", "seconds", "camera", "power"])
def test_passages(installation: Path, mode: str) -> None:
    key: str = {"seconds": "drive-118-300-0", "laps": "drive-118-0-10"}.get(
        mode, "drive-118-0-0"
    )
    d: Operation = Operation(cruise.itinerary(installation, key))
    d.start = d.enter = d.progress = NS
    d.index = d.route.index(118)
    # One decision per tenth second. An anchor then 13.5 s per circuit.
    for i in range(1, 3300):
        now: int = NS + i * NS // 10
        at: int = i % 135
        sample: Row = frame(now, 65 if at == 134 else 26 if not at else None)
        rows: list[Row] = [sample]
        if mode == "power" and i > 140:
            rows.extend(
                {
                    "kind": "raw",
                    "ns": now - j * NS // 30,
                    "values": [0, 0, 0.3, 0.3, 0, 0],
                }
                for j in (2, 1, 0)
            )
        event: Row = step(
            d,
            rows,
            now,
            return_requested=mode == "park" and i >= 145,
            observer=mode != "camera" or i < 145,
        )
        if "withdraw" in event:
            assert mode in ("camera", "power") and d.terminal
            if mode == "camera":
                assert event["withdraw"] == "Progress or exposure deadline" and i > 390
                assert d.laps == 0
            else:
                assert "current" in event["withdraw"]
            return
        if event["index"] != d.route.index(118):
            assert i == {"park": 270, "laps": 1485, "seconds": 3105}[mode]
            assert d.route[d.index] == 114 and d.legs[d.index]["kind"] == "cross"
            assert d.laps == i // 135 - 1
            return
        assert d.route[d.index] == 118
    pytest.fail("missing terminal transition")


@pytest.mark.parametrize(
    "cause",
    [
        "stop",
        "channel",
        "expiry",
        "service",
        "camera",
        "electrical",
        "total",
        "jitter",
        "info",
        "source",
        "late_decode",
        "freeze",
        "decode",
        "B",
    ],
)
def test_owner(installation: Path, cause: str) -> None:
    now: float = time.monotonic()
    pad: Any = Mock(
        leased=True,
        stop_timing={},
        estop=False,
        input_events=[],
        interlock_generation=0,
        channel=SimpleNamespace(session=17, receipt=now, deadline=now + 0.2),
    )
    manager: Any = SimpleNamespace(
        **{
            k: deque(maxlen=32)
            for k in ("scans", "meters", "pairs", "branch_checks", "raw_volts")
        }
    )
    owner: Experiment = Experiment(installation, pad, manager)
    owner.session = 17
    owner.trace = Mock(peak=0)
    owner.resident = owner.ordinary = True
    req: Row = cruise.itinerary(installation, "drive-118-0-0")
    owner.active = Sequence(preview(req, EQUIPMENT), now - 60)
    owner.active.index = req["route"].index(118)
    owner.active.issued = now
    owner.evidence = Evidence(req["stops"])
    owner.evidence.request(118, time.time_ns() - 10000000)
    owner.offset = time.time() - now
    owner.result = {
        "session": 17,
        "drive": req["drive"],
        "phase": "run",
        "pwm": 118,
        "route_deadline": now + (1 if cause == "total" else 100),
        "cruise_deadline": now + (0.3 if cause == "expiry" else 20),
    }
    state: Row = {
        "observer": cause != "camera",
        "camera_age": 0.253805286,
        "camera_progress_ns": time.time_ns() - 76106167,
        "view": frame(time.time_ns() - 253805286),
        "electrical_ready": True,
        "sources_ready": True,
        "missed_batches": 0,
        "fault": "",
        "endpoint": True,
    }
    continues: bool = cause in (
        "jitter",
        "camera",
        "freeze",
        "decode",
        "info",
        "late_decode",
    )
    if cause in ("info", "source"):
        state.update(
            sources_ready=False,
            electrical_ready=cause == "info",
            camera_info_progress_ns=0,
        )
    if cause in ("freeze", "B", "channel", "electrical", "stop"):
        state["camera_progress_ns"] -= NS
    if cause == "B":
        pad.leased = False
        pad.estop = True
        pad.channel_fault = False
    if cause == "decode":
        state["view"]["pipeline_valid"] = False
    if cause == "channel":
        pad.channel.deadline = now
    if cause == "electrical":
        manager.branch_checks.append((0, (3.0, 0.5, 0.0, True)))
    if cause == "service":
        owner.close()
    else:
        # The Uno packet represents integer microseconds. Linux wall
        # time may have a sub-microsecond remainder unlike the Mac mock
        stamp: int = time.time_ns() // 1000 * 1000
        command: Row = {"action": "stop"} if cause == "stop" else {}
        if continues:
            owner.active.issued = now - 0.05
            command = {
                "action": "renew",
                "session": 17,
                "index": owner.active.index,
                "leg": "cruise",
                "sent": now,
            }
            pad.dispatch.return_value = now

        def collect(snapshot: Row, evidence: Row) -> None:
            evidence["rows"].append(
                {"kind": "camera_fault", "pipeline_valid": False, "ns": stamp}
            )
            snapshot.update(observer=False, camera_progress_ns=0)

        state["camera_timing"] = {}
        response: Row = owner.tick(
            command,
            state,
            {"rows": batch(stamp, 118), "overflow": False},
            [],
            now,
            collect if cause == "late_decode" else None,
        )
        if cause == "late_decode":
            assert response["inputs"][-1]["kind"] == "camera_fault"
    if continues:
        assert owner.active and owner.result["pwm"] == 118
        pad.dispatch.assert_called_once()
        assert pad.dispatch.call_args.args[0] > 0
        return
    assert owner.active is None and owner.result["pwm"] == 0
    pad.dispatch.assert_not_called()
    if cause == "B":
        assert owner.result["reason"] == "B emergency stop"
        return
    if cause in ("stop", "expiry", "total"):
        pad.release.assert_called_once()
        assert owner.result["reason"] == (
            "operator cancellation" if cause == "stop" else "cruise expired"
        )
    else:
        pad.protect.assert_called_once()
        assert owner.result["reason"].startswith(
            {
                "channel": "DualSense supervision expired",
                "source": "Missing or ambiguous direct source",
                "service": "process shutdown",
                "electrical": "Feeder 0 filtered study stop",
            }[cause]
        )


def test_console(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("HOME", str(installation.parent))
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    monkeypatch.setattr(attend, "__file__", str(installation / "attend.py"))
    (installation / "train-tools").mkdir()
    (installation / "train-tools/fleet.py").touch()
    monkeypatch.setattr(
        sys, "argv", ["train", "drive", "--voltage", "5.5", "--attended"]
    )
    monitor: Mock = Mock()
    submit: Mock = Mock()
    guard: Mock = Mock()
    monkeypatch.setattr(attend, "monitor", monitor)
    monkeypatch.setattr(attend, "coordinate", guard)
    monkeypatch.setattr(resident, "submit", submit)
    monkeypatch.setattr(
        attend.subprocess, "check_output", Mock(return_value=b'{"ready":false}')
    )
    with pytest.raises(SystemExit):
        attend.main()
    guard.assert_not_called()
    monkeypatch.setattr(
        attend.subprocess, "check_output", Mock(return_value=b'{"ready":true}')
    )
    attend.main()
    command, identifier, path, _ = monitor.call_args.args
    remote: list[str] = shlex.split(command[-1])
    assert [c.args for c in guard.call_args_list] == [
        ("claim", identifier),
        ("check", identifier),
    ]
    assert path.is_file() and remote[remote.index("--train-owner") + 1] == identifier
    monkeypatch.setattr(sys, "argv", remote[remote.index(".local/bin/train") :])
    train.main()
    submit.assert_called_once_with(installation, "drive-118-0-0", identifier)
    with pytest.raises(SystemExit):
        attend.main()


@pytest.mark.parametrize("reason", ["cruise expired", "operator cancellation"])
def test_stop_evidence(
    installation: Path, monkeypatch: pytest.MonkeyPatch, reason: str
) -> None:
    d: Operation = Operation(cruise.itinerary(installation, "drive-118-0-0"))
    now: int = time.time_ns()
    state: Row = {
        "phase": "idle",
        "pending": False,
        "session": 17,
        "reason": reason,
        "zero_ns": now - 1,
        "stop_ns": now - 1000000000,
        "manual_owner": "",
        "autonomous": False,
        "estop": False,
        "park": False,
        "cruise": False,
        "fault": "",
        "ff": [0, 0],
        "duty": 0,
        "programmed": 0,
        "volts": 0,
        "tap_v": [0, 0],
        "endpoint": True,
        "feed": {"alarm": False},
        "adc_age": 0.01,
        "feed_age": 0.01,
    }
    (installation / "17").mkdir()
    command: Row = {
        "action": "run",
        "plan": {"seconds": 420},
        "session": 17,
        "resident": "id",
        "drive": "drive-118-0-0",
    }
    monkeypatch.setattr(train, "send", Mock(return_value=state))
    train.operate(installation, command, d, None, lambda: None)
    assert d.stopped == reason and not d.terminal
    for change in (
        {"tap_v": [0, 0.2]},
        {"zero_ns": 0},
        {"programmed": 118},
        {"autonomous": True},
        {"journal_error": "full"},
        {"estop": True},
    ):
        monkeypatch.setattr(train, "send", Mock(return_value={**state, **change}))
        with pytest.raises(RuntimeError):
            train.operate(installation, command, d, None, lambda: None)
