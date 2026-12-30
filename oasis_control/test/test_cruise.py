# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise the resident wire path, program, deadlines and isolated writer."""

from __future__ import annotations

import fcntl
import json
import shlex
import socket
import subprocess
import sys
import time
from collections import deque
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import resident
from oasis_control.cli import train
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import cruise
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import preview
from oasis_control.train.journal import Journal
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


def test_ambient(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    key: str = cruise.select(installation, None, 5.5, 150, None, ambient=True)
    assert key == "drive-118-150-0-ambient"
    normal: Row = cruise.itinerary(installation, "drive-118-150-0")
    route: Row = cruise.itinerary(installation, key)
    assert cruise.digest(route) != cruise.digest(normal)
    assert route == dict(
        normal, operation=key, drive=dict(normal["drive"], ambient=True)
    )
    assert not preview(route, EQUIPMENT)["issues"]
    forbidden: Mock = Mock(side_effect=AssertionError("Unexpected Aux command"))
    monkeypatch.setattr(resident.subprocess, "Popen", forbidden)
    record: Row = {"drive": route["drive"]}
    with pytest.raises(RuntimeError, match="withdraw"):
        with resident.lighting(record) as check:
            check()
            raise RuntimeError("withdraw")
    forbidden.assert_not_called()
    assert record["aux"] == {"result": "not_requested"} and "aux_off" not in record
    for invalid in (key + "-ambient", key + "-other", "drive-118-0150-0-ambient"):
        with pytest.raises(ValueError):
            cruise.itinerary(installation, invalid)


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
    cruise.check_drive(installation, req)
    (installation / "cruise.json").unlink()
    with pytest.raises(ValueError, match="Changed"):
        cruise.check_drive(installation, req)


@pytest.mark.parametrize("legacy", [False, True])
def test_archived_drives_never_exhaust_cruise(installation: Path, legacy: bool) -> None:
    if not legacy:
        (installation / "cruise.json").unlink()
    # Reproduce the last 344 s of the former allowance, then exceed it
    for sid in range(12):
        folder: Path = installation / str(sid)
        folder.mkdir()
        filename: str = (
            "reservation.interrupted.json" if sid % 2 else "reservation.json"
        )
        (folder / filename).write_text(
            json.dumps({"session": sid, "reserved_s": 8980 if sid == 0 else 3421})
        )
        if sid < 10:
            continue
        for pwm in cruise.VOLTS:
            for suffix in ("0-0", "20-0", "0-2", "0-0-ambient"):
                key: str = f"drive-{pwm}-{suffix}"
                route: Row = cruise.itinerary(installation, key)
                assert train.lookup(installation, key) == cruise.digest(route)
    assert "budget_s" not in cruise.limits(installation)


def test_retired_budget_cannot_change_admission(installation: Path) -> None:
    path: Path = installation / "cruise.json"
    old: Row = json.loads(path.read_text())
    expected: Row = cruise.limits(installation)
    old.pop("budget_s")
    for config in (old, dict(old, budget_s=0)):
        path.unlink()
        path.write_text(json.dumps(config))
        path.chmod(0o400)
        assert cruise.limits(installation) == expected
        assert cruise.itinerary(installation, "drive-118-0-0")["seconds"] == 540


def test_continuous(installation: Path) -> None:
    (installation / "cruise.json").unlink()
    req: Row = cruise.itinerary(installation, "drive-118-0-0")
    assert req["seconds"] == 3420 and req["drive"]["continuous_s"] is None
    assert not preview(req, EQUIPMENT)["issues"]
    cruise.check_drive(installation, req)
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
                    "irms": IRMS,
                    "values": [0, 0, 0.15, 0.15, 0, 0],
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
                assert (
                    event["withdraw"].startswith("Progress or exposure deadline")
                    and i > 390
                )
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
        "journal",
        "jitter",
        "info",
        "source",
        "late_decode",
        "acquire",
        "renew_63",
        "expired_63",
        "late_tick",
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
    acquiring: bool = cause == "acquire"
    delayed: bool = cause in (
        "renew_63",
        "expired_63",
        "late_tick",
        "channel",
        "electrical",
        "source",
        "B",
    )
    count: int = 63 if delayed else 118
    owner.active.index = 0 if acquiring else req["route"].index(count)
    owner.active.issued = now
    owner.evidence = Evidence(req["stops"])
    owner.evidence.request(0 if acquiring else count, time.time_ns() - 10000000)
    owner.offset = time.time() - now
    owner.result = {
        "session": 17,
        "drive": req["drive"],
        "phase": "run",
        "pwm": count,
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
    continues: bool = acquiring or cause in (
        "journal",
        "renew_63",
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
        if continues or delayed:
            owner.active.issued = now - 0.05
            command = {
                "action": "renew",
                "session": 17,
                "index": owner.active.index,
                "leg": "cruise",
                "sent": now,
            }
            if acquiring:
                command.update(
                    index=1, leg="depart", global_origin={"cameras": [{"camera": 16}]}
                )
            if delayed:
                # Session 1798099905362841295, tick 380, monotonic seconds.
                # Receipt was 105.080 ms after send, at steady count 63.
                age: float = 0.201 if cause == "expired_63" else 0.10508014
                owner.active.issued = now - 0.187155005
                owner.active.previous = now - 0.120
                if cause == "expired_63":
                    owner.active.issued = now - 0.230
                command.update(sent=now - age, index=1, leg="depart")
            pad.dispatch.return_value = now

        def collect(snapshot: Row, evidence: Row) -> None:
            evidence["rows"].append(
                {"kind": "camera_fault", "pipeline_valid": False, "ns": stamp}
            )
            snapshot.update(observer=False, camera_progress_ns=0)

        state["camera_timing"] = {}
        if cause == "journal":
            owner.trace.offer.side_effect = BufferError("Owner journal full")
        response: Row = owner.tick(
            command,
            state,
            {"rows": batch(stamp, 0 if acquiring else count), "overflow": False},
            [],
            now - 0.101 if cause == "late_tick" else now,
            collect if cause == "late_decode" else None,
        )
        if cause == "journal":
            pad.protect.assert_not_called()
            assert owner.trace and owner.active and owner.result["pwm"] == count
            assert owner.result["diagnostic_loss"] == 1
            assert "journal full" in owner.result["diagnostic_error"]
            owner.end("B emergency stop", True)
            owner.trace.written = 0
            pad.estop = True
            pad.leased = False
            state.update(programmed=0, duty=0, autonomous=False)
            owner.until = time.monotonic() - 1
            owner.stopped = time.time_ns() - NS
            stamp = time.time_ns() // 1000 * 1000
            owner.tick(
                {},
                state,
                {"rows": batch(stamp, 0), "overflow": False},
                [],
                time.monotonic(),
            )
            assert not owner.trace and owner.result["phase"] == "idle"
            assert owner.result["zero_ns"] == stamp and owner.result["protected"]
            assert (
                owner.result["diagnostic_loss"] > 0
                and "journal_rows" not in owner.result
            )
            return
        if cause == "late_decode":
            assert response["inputs"][-1]["kind"] == "camera_fault"
    if continues:
        assert owner.active and owner.result["pwm"] == (63 if acquiring else count)
        if acquiring:
            assert owner.result["departure_cameras"] == [16]
            assert not owner.depart and not owner.departure_rows
        pad.dispatch.assert_called_once()
        assert pad.dispatch.call_args.args[0] > 0
        if delayed:
            assert pad.dispatch.call_args.args[1] == command["sent"] + 0.2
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
                "expired_63": "Stale client renewal",
                "late_tick": "Decision age",
                "channel": "DualSense supervision expired",
                "source": "Missing or ambiguous direct source",
                "service": "process shutdown",
                "electrical": "Feeder 0 filtered study stop",
            }[cause]
        )


@pytest.mark.parametrize("ambient", [False, True])
def test_console(
    installation: Path, monkeypatch: pytest.MonkeyPatch, ambient: bool
) -> None:
    monkeypatch.setenv("HOME", str(installation.parent))
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    monkeypatch.setattr(attend, "__file__", str(installation / "attend.py"))
    (installation / "train-tools").mkdir()
    (installation / "train-tools/fleet.py").touch()
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "train",
            "drive",
            "--voltage",
            "5.5",
            "--attended",
            *(["--ambient"] if ambient else []),
        ],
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
    local: Path = installation.parent / ".local/state/oasis/train-fleet/falcon"
    pending: Path = (
        installation.parent / ".local/state/oasis/train-console/outstanding.json"
    )
    local.mkdir(parents=True)
    with (local / "maintenance.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_SH)
        # Falcon maintenance alone does not participate in a Station drive
        attend.main()
        assert pending.exists() and monitor.called
        pending.unlink()
        monitor.reset_mock()
        guard.reset_mock()
    failure: subprocess.CalledProcessError = subprocess.CalledProcessError(75, "fleet")
    for errors in ([failure, None], [None, failure, None], [failure, failure]):
        guard.side_effect = errors
        with pytest.raises(SystemExit):
            attend.main()
        assert guard.call_args.args[0] == "cancel"
        monitor.assert_not_called()
        assert pending.exists() == (errors[-1] is failure)
        pending.unlink(missing_ok=True)
        guard.reset_mock(side_effect=True)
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
    submit.assert_called_once_with(
        installation, "drive-118-0-0" + ("-ambient" if ambient else ""), identifier
    )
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


def start_drive(root: Path, x: float | None, clear: bool, pwm: int = 118) -> Operation:
    d: Operation = Operation(cruise.itinerary(root, f"drive-{pwm}-0-0"))
    for i in range(11):
        t: int = NS + i * NS // 10
        event: Row = step(
            d, [dict(frame(t, x), clear=clear)], t, zero_ns=t, confirmed_ns=NS
        )
        if i < 10:
            assert event == {"index": 0}
    assert event["requested"] == 63
    assert ("origin_mm" in event) == (x is not None)
    return d


def ramp_start(root: Path, pwm: int) -> Operation:
    d: Operation = start_drive(root, 110, False, pwm)
    for j in range(3):
        t: int = d.enter + (j + 1) * NS // 10
        result: Row = step(d, [frame(t, 110 - 16 * j)], t)
    assert result["requested"] == 68 and d.departed_ns == t
    return d


@pytest.mark.parametrize("pwm", list(cruise.VOLTS))
def test_quick_ramp(installation: Path, pwm: int) -> None:
    d: Operation = ramp_start(installation, pwm)
    while d.route[d.index] != pwm:
        assert d.legs[d.index]["kind"] == "hold"
        index: int = d.index
        confirmed: int = d.enter + NS // 10
        now: int = confirmed + 3 * NS // 10
        assert step(d, [frame(confirmed)], confirmed, confirmed_ns=0) == {
            "index": index
        }
        assert step(d, [frame(now - 1)], now - 1, confirmed_ns=confirmed) == {
            "index": index
        }
        event: Row = step(d, [frame(now)], now, confirmed_ns=confirmed)
        assert event == {"index": index + 1, "requested": d.route[index + 1]}
    assert d.enter - d.departed_ns <= 48 * NS // 10
    assert d.progress == d.departed_ns and d.laps == 0 and not d.anchor
    # At 118 the first passage is less than ten seconds from cruise entry
    for i in range(2):
        end: int = d.departed_ns + (13 + 14 * i) * NS
        for tick in range(d.last_frame + NS // 10, end - NS // 10, NS // 10):
            assert "withdraw" not in step(d, [frame(tick)], tick)
        rows: list[Row] = [frame(end - NS // 10, 70), frame(end, 24)]
        event = step(d, rows, end)
        assert "crossing" in event and d.laps == i
    assert event["lap"]["duration_ns"] == 14 * NS


@pytest.mark.parametrize("case", ["stall", "park", "timer", "estop", "late", "early"])
def test_ramp_interlocks(installation: Path, case: str) -> None:
    d: Operation = ramp_start(installation, 118)
    if case == "stall":
        for i in range(1, 7):
            t: int = d.departed_ns + i * NS // 10
            event: Row = step(d, [frame(t, 78)], t)
        assert d.index > 2 and event["withdraw"] == "Visible stall or reversal"
    elif case == "park":
        event = step(d, [], d.enter + NS // 10, return_requested=True)
        assert event["requested"] == 63 and d.legs[d.index]["kind"] == "park"
    elif case == "timer":
        assert (
            step(d, [], d.enter + NS // 10, programmed=63)["withdraw"]
            == "Timer conflict"
        )
    elif case == "estop":
        assert step(d, [], d.enter + NS // 10, estop=True)["withdraw"] == "Lost owner"
    else:
        while d.route[d.index] != 118:
            assert "requested" in step(d, [], d.enter + 31 * NS // 100)
        if case == "late":
            event = step(d, [], d.departed_ns + 26 * NS)
            assert "deadline" in event["withdraw"]
        else:
            t = d.departed_ns + 96 * NS // 10
            event = step(d, [frame(t - NS // 10, 70), frame(t, 24)], t)
            assert event["withdraw"] == "Ambiguous early passage"


@pytest.mark.parametrize("origin", [50, 110])
def test_local_departure(installation: Path, origin: int) -> None:
    d: Operation = start_drive(installation, origin, False)
    for j in range(3):
        now: int = d.enter + (j + 1) * NS // 10
        result: Row = step(d, [frame(now, origin - 16 * j)], now)
        if j < 2:
            assert result["index"] == 1
    assert result["motion"][0] == now and result["requested"] == 68
    assert not d.anchor and not d.laps
    assert bool(d.last_passage) == (origin == 50)


@pytest.mark.parametrize(
    "invalid", ["movement", "missing", "stream", "alternating", "lap"]
)
def test_no_fallback(installation: Path, invalid: str) -> None:
    d: Operation = Operation(
        REQUEST if invalid == "lap" else cruise.itinerary(installation, "drive-118-0-0")
    )
    for i in range(20):
        t: int = NS + i * NS // 10
        row: Row = frame(t)
        if invalid == "movement":
            row = frame(t, 100 - i * 3)
        elif invalid == "missing":
            del row["clear"]
        elif invalid == "stream":
            row["pipeline_valid"] = False
        elif invalid == "alternating":
            row["clear"] = bool(i % 2)
        assert step(d, [row], t, confirmed_ns=NS, zero_ns=t) == {"index": 0}


@pytest.mark.parametrize(
    "clear,x,expected",
    [
        (True, None, "clear"),
        (False, None, "occupied"),
        (False, -5, "exit"),
        (False, 110, "visible"),
        (True, 90, ""),
        (None, None, ""),
    ],
)
def test_drive_admission(
    installation: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    clear: bool | None,
    x: float | None,
    expected: str,
) -> None:
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    (installation / "17").mkdir()
    (installation / "17/reservation.interrupted.json").write_text(
        '{"session":17,"reserved_s":3421}'
    )
    key: str = "drive-118-0-0"
    request: Row = cruise.itinerary(installation, key)
    stamp: int = time.time_ns()
    state: Row = {
        "operation_version": 3,
        "generation": 1,
        "sources_ready": True,
        "resident_available": True,
        "stop_path": {"session": 0},
        "observer": True,
        "camera_progress_ns": stamp,
        "view": dict(frame(stamp, x), clear=clear),
        "plan": dict(preview(request, EQUIPMENT), digest=cruise.digest(request)),
    }
    monkeypatch.setattr(train, "send", Mock(return_value=state))
    monkeypatch.setattr(train, "idle", Mock())
    monkeypatch.setattr(sys, "argv", ["train", "preview-drive", "--voltage", "5.5"])
    train.main()
    out: Row = json.loads(capsys.readouterr().out)
    assert "remaining_exposure_s" not in out
    assert out["ready"] is bool(expected)
    if expected:
        assert out["departure_view"] == expected and out["pwm"] == 118
        assert train.prepare(installation, key, resident=True) == state
    else:
        with pytest.raises(ValueError, match="Invalid departure"):
            train.prepare(installation, key, resident=True)


@pytest.mark.parametrize("index", [1, 14])
def test_resident_renewal_limit(installation: Path, index: int) -> None:
    request: Row = cruise.itinerary(installation, "drive-118-0-0")
    plan: Row = preview(request, EQUIPMENT)
    evidence: Evidence = Evidence(request["stops"])
    assert plan["limits"]["drive_renewal_s"] == 0.2
    assert plan["limits"]["dispatch_s"] == 0.1 and plan["limits"]["lease_s"] == 0.25
    msg: Row = {"action": "renew", "index": index}
    sent: float = 10.0
    for age in (0.099, 0.100, 0.199):
        seq: Sequence = Sequence(
            plan, 1.0, index, previous=sent - 0.02, issued=sent - 0.04
        )
        seq.renew(sent, sent + age, event=msg)
        output: tuple[float | None, float] | None = seq.event(sent + age, evidence, msg)
        assert output is not None
        assert output[0] == plan["commands"][index]["duty"]
        assert output[1] == min(sent + 0.2, sent + age + 0.1)
        with pytest.raises(ValueError, match="Stale client renewal"):
            seq.renew(sent, sent + age, event=msg)
    seq = Sequence(plan, 1.0, index, previous=sent - 0.08, issued=sent - 0.1)
    with pytest.raises(ValueError, match="Stale client renewal"):
        seq.renew(sent, sent + 0.151, event=msg)
    for age in (0.200, 0.201):
        seq = Sequence(plan, 1.0, index, previous=sent + 0.98, issued=sent + 0.96)
        with pytest.raises(ValueError, match="Stale client renewal"):
            seq.renew(sent + 1, sent + 1 + age, event=msg)
    for bad in (
        None,
        dict(msg, index=index + 1),
        dict(msg, withdraw="stop"),
        dict(msg, requested=118),
        dict(msg, action="run"),
    ):
        seq = Sequence(plan, 1.0, index, previous=sent - 0.02, issued=sent - 0.04)
        with pytest.raises(ValueError, match="Stale client renewal"):
            seq.renew(sent, sent + 0.100, event=bad)
    for i in (0, len(plan["commands"]) - 2):
        seq = Sequence(plan, 1.0, i, previous=sent - 0.02, issued=sent - 0.04)
        with pytest.raises(ValueError, match="Stale client renewal"):
            seq.renew(sent, sent + 0.105, event=dict(msg, index=i))
    seq = Sequence(
        dict(plan, request=REQUEST),
        1.0,
        index,
        previous=sent - 0.02,
        issued=sent - 0.04,
    )
    with pytest.raises(ValueError, match="Stale client renewal"):
        seq.renew(sent, sent + 0.105, event=msg)
    seq = Sequence(plan, 1.0, index, previous=sent - 0.10, issued=sent - 0.11)
    seq.renew(sent, sent + 0.12, event=msg)
    output = seq.event(sent + 0.12, evidence, msg)
    assert output is not None and output[1] == sent - 0.10 + 0.25
    with pytest.raises(ValueError, match="Event deadline expired"):
        seq.event(sent + 0.151, evidence, {})


@pytest.mark.parametrize(
    "case",
    [
        "current",
        "slow storage",
        "slow directory",
        "low disk",
        "compact",
        "clean stop",
        "no reply",
        "expired storage",
        "late admission",
        "changed generation",
        "changed controller",
        "expired controller",
        "nonzero before launch",
        "stop before launch",
        "changed booking",
        "ambient",
        "ambient mismatch",
        "B",
        "overflow",
        "wrong firmware",
        "nonzero tap",
        "owner",
        "wrong session",
        "different claim",
        "truncated",
        "missing row",
        "aux",
        "bad closure",
        "wrong debit",
        "duplicate",
        "wrong resident",
        "journal error",
        "missing evidence",
        "wrong digest",
        "stale",
        "after zero",
        "link failure",
    ],
)
def test_protected_booking(
    installation: Path, monkeypatch: pytest.MonkeyPatch, case: str
) -> None:
    """Exercise acceptance, the real failure files, closure and duplicate requests."""
    root: Path = installation
    (root / "cruise.json").unlink()
    key: str = "drive-118-0-0" + ("-ambient" if case.startswith("ambient") else "")
    claim: Path = root.parent / "train-fleet/train.json"
    claim.parent.mkdir()
    claim.write_text(json.dumps({"host": "station", "request": "test"}))
    route: Row = cruise.itinerary(root, key)
    plan: Row = dict(preview(route, EQUIPMENT), digest=cruise.digest(route))
    initial: Row = {
        "generation": 4,
        "manual_owner": "",
        "estop": False,
        "autonomous": False,
        "pending": False,
        "supervisor": "pad",
        "stop_path": {
            "session": 0,
            "input_gid": "input",
            "scan_gid": "scan",
            "address": "pad",
            "connections": ["a", "b"],
            "source_ns": time.time_ns(),
        },
        "plan": plan,
    }
    terminal: Row = {}
    starts: list[bytes] = []
    pending: Path = root / "operation.pending"
    ticket: resident.Ticket = resident.Ticket(root, "test", key)

    def hold(record: Row) -> Any:
        record["aux"] = {
            "result": "unverified" if case == "aux" else "already_on",
            "exit_code": 0,
        }
        return nullcontext(lambda: None)

    def status(path: Path, msg: Row) -> Row:
        assert msg == {"action": "status"}
        if not terminal:
            return initial
        folder: Path = path / str(terminal["session"])
        if case == "bad closure":
            (folder / "closure.json").write_text("{}")
        if case == "missing evidence":
            (folder / "failure.json").unlink(missing_ok=True)
        return terminal

    preview_calls: list[Row] = []
    rejected: bool = case in (
        "late admission",
        "changed generation",
        "changed controller",
        "expired controller",
        "nonzero before launch",
        "stop before launch",
        "changed booking",
    )
    sync: Any = train.os.fsync
    delayed: bool = False

    def flush(fd: int) -> None:
        nonlocal delayed
        sync(fd)
        if pending.exists() and not delayed:
            delayed = True
            if case in ("slow storage", "expired storage"):
                # The reported pending file lagged acceptance by at least 153 ms
                time.sleep(0.16 if case == "slow storage" else 1.01)
            if case == "changed booking":
                pending.write_text("{}")

    monkeypatch.setattr(train.os, "fsync", flush)
    mkdir: Any = Path.mkdir

    def delayed_mkdir(folder: Path, *args: Any, **kwargs: Any) -> None:
        if case == "slow directory" and folder.name.isdigit():
            time.sleep(0.16)
        mkdir(folder, *args, **kwargs)

    monkeypatch.setattr(Path, "mkdir", delayed_mkdir)

    def run(path: Path, msg: Row, wait: Any = None) -> Row:
        if msg["action"] == "preview":
            assert pending.is_file() and delayed and not starts
            assert msg == {
                "action": "preview",
                "drive": key,
                "digest": plan["digest"],
                "resident_preview": True,
            }
            preview_calls.append(msg)
            if case == "late admission":
                time.sleep(0.11)
            tick: int = time.time_ns()
            stop: Row = dict(
                initial["stop_path"], deadline=time.monotonic() + 0.18, source_ns=tick
            )
            if case == "changed controller":
                stop["input_gid"] = "other"
            if case == "expired controller":
                stop["deadline"] = time.monotonic()
            return dict(
                initial,
                stop_path=stop,
                generation=5 if case == "changed generation" else 4,
                resident_available=True,
                operation_version=3,
                sources_ready=True,
                observer=True,
                camera_progress_ns=tick,
                view=frame(tick, 50),
                phase="idle",
                park=False,
                cruise=False,
                estop=case == "stop before launch",
                fault="",
                ff=[0, 0],
                endpoint=True,
                duty=0,
                programmed=0,
                volts=0,
                feed={"alarm": False},
                tap_v=[0, 1 if case == "nonzero before launch" else 0],
                adc_age=0.01,
                feed_age=0.01,
            )
        assert msg["action"] == "run" and len(preview_calls) == 1
        starts.append(pending.read_bytes())
        sid: int = msg["session"]
        folder: Path = path / str(sid)
        (path / "estop").touch()
        now: int = time.time_ns()
        last: Row = {
            "session": sid,
            "operation": key,
            "resident": "test",
            "phase": "idle",
            "protected": True,
            "stop_ns": now - 1,
            "zero_ns": now,
            "pwm": 0,
            "reason": "B emergency stop" if case == "B" else "Sustained current",
        }
        scan: Row = {
            "kind": "uno",
            "ns": now,
            "firmware_reported": True,
            "pwm": 0,
            "v": 0,
            "tap_v": [0, 0],
            "snapshot": [0] * 9 + [768, 768],
        }
        if case == "wrong firmware":
            scan["snapshot"][9] = 25344
        if case == "after zero":
            scan["ns"] += 1
        owner: Experiment = Experiment(root, Mock(), Mock())
        owner.stopped = now - 1
        owner.result = dict(last, drive=route["drive"])
        owner.seq = 3 if case == "missing row" else 2
        owner.overflow = case == "overflow"
        journal: Path = folder / "owner.jsonl"
        owner.trace = Journal(journal.open("x"))
        owner.trace.offer({"request": msg, "plan": plan})
        owner.trace.offer(
            {"seq": 0, "measurements": {"rows": [scan], "overflow": owner.overflow}}
        )
        owner.trace.offer(
            {"seq": 1, "result": last, "measurements": {"rows": [], "overflow": False}}
        )
        owner.close()
        terminal.update(
            owner.result,
            manual_owner="",
            estop=True,
            pending=False,
            autonomous=False,
            park=False,
            cruise=False,
            fault="",
            ff=[0, 0],
            duty=0,
            programmed=0,
            volts=0,
            tap_v=[0, 0],
            endpoint=True,
            feed={"alarm": False},
            adc_age=0.01,
            feed_age=0.01,
        )
        if case in ("compact", "clean stop"):
            terminal.update(
                owner_accepted=True,
                positive_pwm=True,
                diagnostic_loss=2,
                zero_scan=scan,
                digest=plan["digest"],
            )
            journal.unlink()
            if case == "clean stop":
                terminal.update(
                    protected=False, estop=False, reason="operator cancellation"
                )
                (path / "estop").unlink()
        if case == "no reply":
            terminal.clear()
            raise TimeoutError("Lost owner acknowledgment")
        if case == "wrong session":
            terminal["session"] += 1
        if case == "nonzero tap":
            terminal["tap_v"] = [0, 0.8]
        if case == "stale":
            terminal["feed_age"] = 1
        if case == "owner":
            terminal["manual_owner"] = "pad"
        if case == "journal error":
            terminal["journal_error"] = "disk"
        if case == "truncated":
            journal.write_bytes(journal.read_bytes()[:-1])
        if case == "different claim":
            claim.write_text("{}")
        if case == "duplicate":
            (folder / "reservation.json").write_bytes(starts[0])
        changes: dict[str, Row] = {
            "wrong debit": {"reserved_s": 1},
            "wrong digest": {"digest": "bad"},
            "wrong resident": {"resident": "another"},
        }
        if case in changes:
            pending.write_text(json.dumps({**json.loads(starts[0]), **changes[case]}))
        if case == "link failure":
            monkeypatch.setattr(train.os, "link", Mock(side_effect=OSError("full")))
        return terminal

    read: Any = Path.read_text
    monkeypatch.setattr(
        Path,
        "read_text",
        lambda p, *a, **kw: (
            "MemAvailable: 4096000 kB"
            if str(p) == "/proc/meminfo"
            else read(p, *a, **kw)
        ),
    )
    monkeypatch.setattr(
        train.shutil,
        "disk_usage",
        lambda path: SimpleNamespace(free=4096 if case == "low disk" else 4 * 1024**3),
    )
    monkeypatch.setattr(train, "prepare", lambda *a, **kw: initial)
    monkeypatch.setattr(train, "send", run)
    monkeypatch.setattr(resident, "send", status)
    if case != "ambient":
        monkeypatch.setattr(resident, "lighting", hold)

    def fresh(peer: socket.socket, proposal: Row) -> None:
        assert (
            delayed and pending.exists() and (root / str(proposal["session"])).is_dir()
        )
        assert proposal["prepared_ns"] and "accepted_ns" not in proposal

    monkeypatch.setattr(resident, "confirm", fresh)
    request: Row = {
        "resident": "test",
        "operation": key,
        "attended": True,
        "sent": time.monotonic(),
    }
    for _ in range(2):
        a, b = socket.socketpair()
        with a, b:
            resident.run_request(root, a, request)
            b.recv(65536)
    result: Row = ticket.read()
    if rejected:
        assert not starts and result["outcome"] == "failed"
        assert len(preview_calls) == (0 if case == "changed booking" else 1)
        assert result["launch"] == "not_sent" and result["booking"] == "not_started"
        assert "owner" not in result and "withdrawn" not in result
        assert not (root / str(result["session"])).exists() and pending.exists()
        return
    if case == "clean stop":
        assert (
            result["outcome"] == "completed"
            and result["withdrawn"]
            and len(starts) == 1
        )
        assert result["booking"] == "archived" and result["last_stage"] == "withdrawn"
        assert not pending.exists() and train.lookup(root, key) == plan["digest"]
        train.idle(terminal, None, time.time_ns())
        return
    assert result["outcome"] == "failed" and len(starts) == 1, result.get("failure")
    assert result["closed_ns"] and (not ticket.current.exists())
    assert (root / "estop").exists()
    saved: Path = root / str(result["session"]) / "reservation.interrupted.json"
    if case in (
        "current",
        "B",
        "ambient",
        "slow storage",
        "expired storage",
        "slow directory",
        "low disk",
        "compact",
    ):
        if case == "compact":
            assert (saved.parent / "terminal.json").exists() and not (
                saved.parent / "owner.jsonl"
            ).exists()
            assert result["last_stage"] == "withdrawn"
        assert result["booking"] == "archived", result.get("booking_error")
        assert saved.read_bytes() == starts[0] and (not pending.exists())
        assert train.lookup(root, key) == plan["digest"]
        with pytest.raises(RuntimeError):
            train.idle(terminal, None, time.time_ns())
    else:
        assert result["booking"] == "unresolved"
        assert pending.exists() and (not saved.exists())
        with pytest.raises(ValueError, match="pending"):
            cruise.check_drive(root, route)


def test_td5_long_drive(installation: Path) -> None:
    """Run a simulated 50-minute cruise with repeated off-camera outages."""
    (installation / "cruise.json").unlink()
    key: str = cruise.select(installation, None, 5, None, None)
    assert key == "drive-106-0-0"
    d: Operation = ramp_start(installation, 106)
    while d.route[d.index] != 106:
        stamp: int = d.enter + NS // 2
        assert "withdraw" not in step(d, [frame(stamp)], stamp)
    assert d.drive["expected_rail_v"] == 4.945
    start: int = d.enter
    for i in range(1, 30001):
        now: int = start + i * NS // 10
        at: int = i % 150
        rows: list[Row] = (
            []
            if 15 <= at < 22
            else [frame(now, 65 if at == 149 else 26 if at == 0 else None)]
        )
        event: Row = step(d, rows, now, observer=bool(rows))
        assert "withdraw" not in event
    assert d.laps == 199 and d.route[d.index] == 106


@pytest.mark.parametrize(
    "stage", ["pointer", "prepared", "accepted", "dispatch_pending", "closed"]
)
def test_drive_restart(tmp_path: Path, stage: str) -> None:
    t: resident.Ticket = resident.Ticket(tmp_path, "abc", "drive-106-0-0")
    assert t.create()
    record: Row = t.read()
    if stage == "pointer":
        t.path.unlink()
    elif stage == "closed":
        record.update(closed_ns=time.time_ns(), outcome="failed")
        resident.durable(t.path, record)
    else:
        record.update(stage=stage)
        resident.durable(t.path, record)
    resident.recover(tmp_path)
    closed: Row = t.read()
    assert not t.current.exists() and not t.create()
    if stage == "closed":
        assert closed == record
    else:
        assert closed["outcome"] == "interrupted"
        assert (closed.get("launch") == "not_sent") == (stage != "dispatch_pending")
    resident.recover(tmp_path)
    assert t.read() == closed


def test_delayed_publication() -> None:
    from threading import Event

    from oasis_control.train.diagnostics import Diagnostics

    stalled: Event = Event()
    release: Event = Event()
    d: Diagnostics = Diagnostics()

    def delay() -> None:
        stalled.set()
        release.wait(2)
        raise OSError("publisher stopped")

    try:
        d.submit(delay)
        assert stalled.wait(1)
        for _ in range(100):
            d.submit(lambda: None)
        assert d.dropped == 68
    finally:
        release.set()
        d.close()
    assert d.failed == 1


@pytest.mark.parametrize(
    "x,duration,ok",
    [
        (20.978545976, 150, True),
        (55, 150, False),
        (-16, 150, True),
        (-16, 80, False),
        (None, 150, False),
    ],
)
def test_pulse_preview(
    installation: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    x: float | None,
    duration: int,
    ok: bool,
) -> None:
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    (installation / "cruise.json").unlink()
    request: Row = cruise.itinerary(installation, "drive-j1-reverse-59-150-trial")
    stamp: int = time.time_ns()
    state: Row = {
        "operation_version": 3,
        "generation": 1,
        "sources_ready": True,
        "resident_available": True,
        "stop_path": {"session": 0},
        "observer": True,
        "camera_progress_ns": stamp,
        "view": frame(stamp, x),
        "plan": dict(preview(request, EQUIPMENT), digest=cruise.digest(request)),
    }
    monkeypatch.setattr(train, "send", Mock(return_value=state))
    monkeypatch.setattr(train, "idle", Mock())
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "train",
            "preview-drive",
            "--reverse",
            "--pwm",
            "59",
            "--pulse-ms",
            str(duration),
            "--commissioning",
        ],
    )
    train.main()
    out: Row = json.loads(capsys.readouterr().out)
    assert out["ready"] is ok
    assert "origin_mm" not in out and out["feasibility"]["direction"] == "reverse"
    if duration == 150:
        assert out["max_s"] == 7
    if x is not None:
        assert out["feasibility"]["rear_mm"] == pytest.approx(x)
        assert out["feasibility"]["required_mm"] > 60
    if duration != 150:
        assert out["feasibility"]["alternatives"][0]["target_ms"] == 150


@pytest.mark.parametrize("busy,visible", [(True, False), (False, True), (False, False)])
def test_passive_survey(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, busy: bool, visible: bool
) -> None:
    status: Row = {
        "phase": "run" if busy else "idle",
        "view": frame(100, 10 if visible else None),
    }
    contact: Mock = Mock(return_value=status)
    delay: Mock = Mock()
    monkeypatch.setattr(train, "send", contact)
    monkeypatch.setattr(time, "sleep", delay)
    assert train.survey(tmp_path) == status
    assert contact.call_count == (1 if busy or visible else 2)
    assert delay.call_count == contact.call_count - 1
    for c in contact.call_args_list:
        assert c.args == (tmp_path, {"action": "status", "pulse_preview": True})


def test_blocked_pulse_keeps_survey(
    installation: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    (installation / "cruise.json").unlink()
    state: Row = {"estop": True, "view": frame(time.time_ns(), -19)}
    send: Mock = Mock(side_effect=[state, RuntimeError("Station E-stop latched")])
    monkeypatch.setattr(train, "send", send)
    monkeypatch.setattr(
        sys,
        "argv",
        "train preview-drive --reverse --pwm 59 --pulse-ms 150 --commissioning".split(),
    )
    train.main()
    result: Row = json.loads(capsys.readouterr().out)
    assert not result["ready"] and result["blocked"] == "Station E-stop latched"
    assert result["rear_m"] == pytest.approx(-0.019)
    assert result["feasibility"]["margin_mm"] == pytest.approx(4)
    assert result["feasibility"]["exposure_ns"] == state["view"]["ns"]
    assert result["observation_source"] == "passive survey"
    assert [c.args[1]["action"] for c in send.call_args_list] == ["status", "preview"]


@pytest.mark.parametrize(
    "electrical,issue,reason",
    [
        (True, None, "CameraInfo progress"),
        (False, "Qualified conductor state age 222 ms", "state age 222"),
        (False, "/test has 2 publishers", "/test has 2 publishers"),
        (False, None, "Electrical readiness unavailable"),
        (None, None, "Source readiness unknown"),
    ],
)
def test_refused_pulse_sources(
    installation: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    electrical: bool | None,
    issue: str | None,
    reason: str,
) -> None:
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    (installation / "cruise.json").unlink()
    key: str = "drive-j1-reverse-59-150-trial"
    request: Row = cruise.itinerary(installation, key)
    stamp: int = time.time_ns()
    state: Row = {
        "operation_version": 3,
        "generation": 1,
        "sources_ready": False,
        "electrical_ready": electrical,
        "electrical_issue": issue,
        "resident_available": True,
        "stop_path": {"session": 0},
        "observer": True,
        "camera_progress_ns": stamp,
        "camera_info_progress_ns": 0,
        "camera_age": 0.178215581,
        "adc_age": 0.04,
        "feed_age": 0.03,
        "view": frame(stamp, -21.46),
        "plan": dict(preview(request, EQUIPMENT), digest=cruise.digest(request)),
    }
    send: Mock = Mock(return_value=state)
    monkeypatch.setattr(train, "send", send)
    monkeypatch.setattr(train, "idle", Mock())
    with pytest.raises(RuntimeError, match=reason) as refusal:
        train.prepare(installation, key, resident=True)
    send.assert_called_once()
    assert "adc_age_s=0.04" in str(refusal.value)
    monkeypatch.setattr(
        sys,
        "argv",
        "train preview-drive --reverse --pwm 59 --pulse-ms 150 --commissioning".split(),
    )
    train.main()
    out: Row = json.loads(capsys.readouterr().out)
    assert not out["ready"] and reason in out["blocked"]
    assert all(
        c.args[1]["action"] in ("status", "preview") for c in send.call_args_list
    )
    assert train.source_failure({"sources_ready": True}) == ""


def test_bridge_stripe(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    # Synthetic timing over two archived static panel detections, V1 and D1
    from oasis_control.train import stripe

    from .test_station_stripe import source

    a: Row = source(14900000000, 20)
    b: Row = source(14960000000, 21)
    c: Row = b["contact"]
    p: Row = c["candidates"][0]
    p.update(
        u_px=445.22663516482345,
        v_px=297.02623180520715,
        side_y_m=0.1907597382029075,
        edge_m=0.17487624106821215,
        s_m=0.175506502926811,
    )
    c["s_m"] = p["s_m"]
    b["stripe"] = stripe.measurement(c, b["sequence"], b["publisher"])
    key: str = "drive-106-0-2"
    old: Row = cruise.itinerary(installation, key)
    now: int = 15 * NS
    with pytest.raises(ValueError, match="No reviewed"):
        cruise.fixed_view(old, a, now)
    monkeypatch.setattr(cruise, "FIXED_106_STRIPE", stripe.DIGEST)
    request: Row = cruise.itinerary(installation, key)
    assert cruise.digest(request) != cruise.digest(old)
    assert (
        "stripe_registration"
        not in cruise.itinerary(installation, "drive-118-0-0")["policy"]
    )
    assert cruise.fixed_view(request, a, now)["rear_m"] > 0.042
    assert train.departure_view(a, request["policy"]) == "visible"
    d: Operation = Operation(request)
    d.start = d.enter = d.progress = NS
    d.index = d.route.index(106)
    first: Row = step(d, [a, b], now)
    assert "crossing" in first and not d.laps
    assert first["crossing"]["samples"][0][1] == pytest.approx(62.55, abs=0.1)
    assert first["crossing"]["samples"][1][1] == pytest.approx(31.0, abs=0.1)
    assert a.get("rear_m") is b.get("rear_m") is None
    b["stripe"]["registration"] = "other"
    failed: Operation = Operation(request)
    failed.start = failed.enter = failed.progress = NS
    failed.index = failed.route.index(106)
    assert "withdraw" in step(failed, [a, b], now) and failed.terminal
    monkeypatch.setattr(cruise, "FIXED_106_STRIPE", "other")
    with pytest.raises(ValueError, match="Unpaired"):
        Operation(cruise.itinerary(installation, key))
