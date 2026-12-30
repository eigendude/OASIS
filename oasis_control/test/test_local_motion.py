# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Replay the resident and owner with inert publishers and independent clocks."""

from __future__ import annotations

import json
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.measurement.crossing import crossing
from oasis_control.measurement.support import Row
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train import jog
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.regulation import CIRCUIT
from oasis_control.train.supervision import Channel

from .test_experiment import STOPS
from .test_experiment import batch
from .test_fixed_departure import exposure
from .test_fixed_departure import state
from .test_station_contact import physical
from .test_station_delivery import frame


MS: int = 1000000


@pytest.fixture
def installation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    (tmp_path / "equipment.json").write_text(
        json.dumps({"equipment": PROFILE["equipment"]})
    )
    monkeypatch.setattr(cruise, "check_files", Mock())
    monkeypatch.setattr("oasis_control.nodes.station_experiment.check_files", Mock())
    monkeypatch.setattr(cruise, "guard", Mock())
    return tmp_path


def test_routes(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    for count, v, duration in [
        (59, None, 151),
        (-59, None, 150),
        (True, None, 150),
        (59, 2.6, 150),
        (None, float("nan"), 150),
        (59, None, None),
        (118, None, 150),
    ]:
        with pytest.raises(ValueError):
            cruise.select(
                installation,
                count,
                v,
                None,
                None,
                reverse=True,
                commissioning=True,
                pulse_ms=duration,
            )
    for override in (
        {"seconds": 2},
        {"laps": 1},
        {"speed": 0.5},
        {"ambient": True},
        {"commissioning": False},
    ):
        opts: Row = {
            "seconds": None,
            "laps": None,
            "reverse": True,
            "commissioning": True,
            "pulse_ms": 150,
        }
        opts.update(override)
        with pytest.raises(ValueError):
            cruise.select(installation, 59, None, **opts)
    with pytest.raises(ValueError):
        cruise.itinerary(installation, "drive-j1-reverse-59-150")
    monkeypatch.setitem(jog.CALIBRATED, ("reverse", 59, 150), -2.65)
    key: str = cruise.select(
        installation, None, 2.65, None, None, reverse=True, pulse_ms=150
    )
    assert key == "drive-j1-reverse-59-150"
    assert cruise.itinerary(installation, key)["drive"]["expected_rail_v"] == -2.65
    assert cruise.select(installation, None, 5.5, None, None) == "drive-118-0-0"
    assert cruise.select(installation, None, 5, None, None) == "drive-106-0-0"


def scans(t: int, count: int, reverse: bool) -> list[Row]:
    rows: list[Row] = batch(t, count)
    r: Row = rows[0]
    if reverse:
        raw: list[int] = list(r["snapshot"])
        raw[9] |= 0x1000
        raw[11:15], raw[15:19] = raw[15:19], raw[11:15]
        r.update(snapshot=tuple(raw), pwm=-count, v=-r["v"], tap_v=r["tap_v"][::-1])
    return rows


@pytest.mark.parametrize(
    "fault",
    [
        "reverse",
        "reverse edge",
        "late camera",
        "late overflow",
        "dispatch delay",
        "firmware expiry",
        "forward",
        "withdrawal trip",
        "zero drift",
        "moved",
        "delayed",
        "stationary",
        "lost",
        "reordered",
        "stale",
        "B",
        "stop",
        "drop",
        "wrong",
        "rollback",
        "pickup",
        "wrong pin",
        "polarity",
        "timer",
        "hot",
        "late",
        "stop selection",
        "expiry",
        "missing",
        "jump",
        "cancel",
        "power",
        "trip",
    ],
)
@pytest.mark.parametrize("bridge", [False, True])
def test_owner(
    installation: Path, monkeypatch: pytest.MonkeyPatch, fault: str, bridge: bool
) -> None:
    now: int = 100 * NS
    root: Path = installation
    reverse: bool = fault != "forward"
    origin: float = 85 if not reverse else (-20 if fault == "reverse edge" else -15)
    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(time, "time", lambda: now / NS)
    monkeypatch.setattr(time, "monotonic", lambda: now / NS)
    monkeypatch.setattr(time, "monotonic_ns", lambda: now)
    monkeypatch.setenv("OASIS_STATION_DIR", str(root))
    monkeypatch.setattr(StationInput, "supervisor", property(lambda s: "pad"))
    monkeypatch.setattr(StationManager, "single_writer", property(lambda s: True))
    node: ConductorManagerNode = ConductorManagerNode()
    pad: StationInput = node._station_input
    m: StationManager = node._station_manager
    pad.initialize()
    m.enable_snapshots()
    ch: Channel = Channel(101, "pad", b"x", b"y", (), now, 100, 100.2)
    monkeypatch.setattr(pad, "stop_path", lambda sid: ch)
    monkeypatch.setattr(pad, "_channel_live", lambda: ch.alive(now / NS, now))
    owner: Experiment = Experiment(root, pad, m)
    key: str = cruise.select(
        root, 59, None, None, None, reverse=reverse, pulse_ms=150, commissioning=True
    )
    r: Row = cruise.itinerary(root, key)
    worker: Operation = Operation(r)
    plan_id: str = cruise.digest(r)
    rid: str = "a" * 32
    (root / "101").mkdir()
    msg: Row = {"action": "preview", "drive": key, "digest": plan_id}
    selected: int = 0
    issued: int = 0
    writes: list[tuple[int, float]] = []
    publish = m.set_motor_pwm

    def send(v: float, rev: bool, *, renew: bool = False) -> None:
        nonlocal now
        if v:
            assert rev == reverse
            writes.append((now, v))
        publish(v, rev, renew=renew)
        if v and fault == "dispatch delay":
            now += 160 * MS

    monkeypatch.setattr(m, "set_motor_pwm", send)
    for i in range(130):
        now += 40 * MS
        if fault == "firmware expiry" and issued and not owner.stopped:
            now += 251 * MS
        if not (
            fault in ("expiry", "dispatch delay", "firmware expiry")
            and issued
            or fault == "expiry"
            and selected
        ):
            assert ch.advance(now / NS, now, now)
        pin: bool = reverse if selected and fault != "missing" else not reverse
        count: int = (
            round(abs(m.motor_duty_cycle) * 1023 - 0.5) if m.motor_duty_cycle else 0
        )
        if count:
            assert count == 59 and selected and now - selected > 333 * MS
            if fault == "B":
                pad.protect()
            if fault == "drop":
                pad.release()
                pad.channel_fault = True
            if fault == "stop":
                msg = {"action": "stop"}
            if fault == "wrong pin":
                pin = not reverse
            if fault == "timer":
                count = 63
            if fault in ("delayed", "firmware expiry"):
                count = 0
        rows: list[Row] = scans(now, count, pin)
        if count and fault == "polarity":
            rows[0]["v"] = 2.6
        if count and fault == "pickup":
            rows[0].update(v=0, tap_v=[0, 0])
        if (count and fault == "trip") or (
            issued and not count and fault == "withdrawal trip"
        ):
            rows[1]["values"][2] = 0.36
        if fault == "power" and issued:
            rows[1]["values"][4] = -1
        if fault == "hot" and selected:
            rows[0]["tap_v"] = [1, 1]
        if fault == "stop selection" and selected:
            msg = {"action": "stop"}
        if fault == "cancel" and selected:
            owner.result["return_requested"] = True
        stamp: int = now - (100 + i % 2 * 40) * MS
        dx: float = 0
        if fault == "zero drift" and i > 5 or fault == "moved" and selected:
            dx = 6
        if issued and stamp > issued and fault != "stationary":
            dx = min(20, (stamp - issued) / MS * 0.09)
            if fault == "wrong":
                dx = -dx
            if fault == "rollback" and dx >= 20:
                dx = 8
            if fault == "jump":
                dx = 20
        x: float = origin + (dx if reverse else -dx)
        view: Row = frame(stamp, None if fault == "lost" and issued else x)
        if bridge:
            initial: float = 240 if reverse else 144
            view = physical(
                stamp, None if fault == "lost" and issued else initial + (origin - x)
            )
        if not i % 2:
            rows.append(view)
        if fault == "reordered" and selected:
            rows.append(view)
        if fault == "late" and count:
            rows[0]["ns"] -= 80 * MS
        s: Row = {
            "phase": "idle",
            "observer": True,
            "supervisor": "pad",
            "manual_owner": "",
            "estop": pad.estop,
            "endpoint": True,
            "fault": "",
            "ff": [0, 0],
            "programmed": rows[0]["pwm"],
            "volts": rows[0]["v"],
            "tap_v": rows[0]["tap_v"],
            "firmware_direction": "reverse" if pin else "forward",
            "missed_batches": 0,
            "duty": m.motor_duty_cycle,
            "autonomous": pad.leased,
            "view": view,
            "camera_progress_ns": now,
            "electrical_ready": True,
        }
        msg["sent"] = now / NS
        s.update(camera_age=(now - stamp) / NS, camera_timing={})
        delayed: list[Row] = []
        if fault in ("late camera", "late overflow") and owner.transition and not i % 2:
            delayed.append(rows.pop())
            s["view"] = frame(now - 201 * MS, origin)

        def collect(state: Row, packet: Row) -> None:
            if delayed:
                state["view"] = delayed.pop()
                packet["rows"].append(state["view"])
                packet["overflow"] |= fault == "late overflow"

        reply: Row = owner.tick(
            msg,
            s,
            {"overflow": False, "rows": rows},
            [],
            now / NS,
            collect if fault.startswith("late ") else None,
        )
        if not i:
            plan: Row = reply["plan"]
            assert not plan["issues"]
            (root / "operation.pending").write_text(
                json.dumps(
                    {
                        "session": 101,
                        "resident": rid,
                        "supervision": "dualsense",
                        "digest": plan_id,
                        "reserved_s": 8,
                        "recording": "operational",
                    }
                )
            )
            msg.update(
                action="run",
                session=101,
                resident=rid,
                supervisor="pad",
                generation=reply["generation"],
                plan=plan,
                mode="event",
                clear=r["topology"],
                recording="operational",
                pre_roll_s=0,
            )
            continue
        result: Row = owner.result
        selected = result.get("selected_ns", 0)
        issued = result.get("issued_ns", 0)
        if not owner.trace:
            break
        if result["phase"] == "withdrawal":
            msg = {"action": "status", "session": 101}
            continue
        decision: Row = worker.step({**s, **reply, **result}, now + 1)
        if fault == "stale" and decision["index"]:
            decision["selected_ns"] = 1
        msg = dict(
            decision,
            action="renew",
            leg="pulse" if decision["index"] else "origin",
            decision_ns=now + 1,
            session=101,
        )
    assert not pad.leased and not m.motor_duty_cycle and not owner.trace
    assert len(writes) <= 1
    if fault in ("reverse", "reverse edge", "forward", "late camera"):
        assert result["reason"] == "completed", result
        if bridge:
            assert result["feasibility"]["source"] == "Station T0 rear contact"
            assert result["rest_mm"] == pytest.approx(220 if reverse else 164)
        assert (
            result["transition"] == "rest verified"
            and result["zero_ns"] > result["stop_ns"]
        )
        assert (
            result["issued_ns"]
            < result["powered_ns"]
            <= result["polarity_ns"]
            <= result["stop_ns"]
        )
        assert result["rest_ns"] > result["off_ns"] > result["stop_ns"]
        assert result["observed_pwm"] == (-59 if reverse else 59)
        assert result["motion"]["displacement_m"] == pytest.approx(
            -0.02 if reverse else 0.02, abs=0.004
        )
        timing: Row = result["pulse_timing"]
        assert timing["target_ns"] == 150 * MS and timing["offset_ns"] == 10 * MS
        assert (
            timing["first_signed_rail_ns"]
            <= timing["last_signed_rail_ns"]
            < timing["first_zero_ns"]
        )
        assert timing["applied_duration_ns"] is None
        assert len(writes) == 1 and 150 * MS <= result["stop_ns"] - issued < 190 * MS
    else:
        assert result["reason"] != "completed", result
        if fault in (
            "stop selection",
            "cancel",
            "missing",
            "reordered",
            "zero drift",
            "stale",
            "hot",
            "expiry",
            "moved",
        ):
            assert not writes
        if fault not in ("stop", "stop selection"):
            assert pad.estop


def test_reverse_wrap_handoff() -> None:
    d: departure.Direct = departure.Direct()
    d.single = True
    d.until = 10 * NS
    travel: departure.Travel = departure.Travel(
        PROFILE["policy"], attended=True, reverse=True
    )
    for i in range(11):
        t: int = NS + i * 100 * MS
        d.receive(exposure(t, 2, 0.03), t, i, b"exact")
    travel.begin(departure.origin(state(d, t, 0.03), t, attended=True), t)
    for j in range(1, 4):
        t += 100 * MS
        x: float = 0.03 - 0.02 * j
        d.receive(exposure(t, 2, x), t, 10 + j, b"exact")
        report: Row = travel.update(state(d, t, x, -0.2), t, 2 * NS + 1, True)
    assert report["rear_m"] == pytest.approx(-0.03)
    assert report["measured"][0]["displacement_m"] == pytest.approx(-0.04)
    t += 100 * MS
    d.receive(exposure(t, 4, CIRCUIT - 0.05), t, 14, b"exact")
    assert "measured" not in travel.update(
        state(d, t, -0.05, -0.2), t, 2 * NS + 1, False
    )
    assert crossing((0, -5), (0.1, 7)) is None
    assert crossing((0, -5), (0.1, 7), reverse=True)


@pytest.mark.parametrize("shift", [-3600, -1, 1, 3600])
def test_pulse_clock(monkeypatch: pytest.MonkeyPatch, shift: int) -> None:
    wall: int = 10000 * NS
    clock: int = 5 * NS
    monkeypatch.setattr(time, "monotonic_ns", lambda: clock)
    g: jog.Interlock = jog.Interlock({"pulse_ms": 150}, PROFILE["policy"], wall)
    g.issued, g.issued_mono_ns = wall, clock
    monkeypatch.setattr(time, "time_ns", lambda: wall + shift * NS)
    clock += 80 * MS
    g.dispatched(5.1)
    clock += 70 * MS - 1
    assert not g.due()
    clock += 1
    assert g.due()
    clock += 260 * MS
    assert g.due()


def idle_sample(t: int) -> Row:
    def source(i: int) -> Row:
        return {"source": t, "gid": f"{i + 1:032x}", "count": 1, "age_ns": 0}

    return {
        "phase": "idle",
        "estop": False,
        "pending": False,
        "autonomous": False,
        "cruise": False,
        "park": False,
        "manual_owner": "",
        "child": False,
        "supervisor": "pad",
        "generation": 7,
        "firmware_direction": "forward",
        "fault": "",
        "ff": [0, 0],
        "duty": 0,
        "programmed": 0,
        "endpoint": True,
        "volts": 0,
        "tap_v": [0, 0],
        "feed": {"alarm": False},
        "adc_age": 0,
        "feed_age": 0,
        "observer": True,
        "resident_available": True,
        "sources_ready": True,
        "camera_progress_ns": t,
        "camera_info_progress_ns": t,
        "view": frame(t, -20),
        "operation_version": 3,
        "source_evidence": {
            "electrical": {str(i): source(i) for i in range(6)},
            "publication": source(6),
            "image": source(7),
            "info": dict(source(8), counts=[1, 1]),
            "before": {"counts": {str(i): ["topic", 1] for i in range(6)}},
            "qualified_mono": t / NS,
            "period_s": 0.05,
            "latest": batch(t),
            "checks": [],
        },
    }


@pytest.mark.parametrize(
    "case",
    [
        "progress",
        "latched",
        "owner",
        "direction",
        "generation",
        "duplicate",
        "writer",
        "stale",
        "trip",
        "frozen",
        "deadline",
        "starved",
    ],
)
def test_passive_barrier(
    case: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from oasis_control.cli import train

    n: int = 0

    def query(root: Path, request: Row) -> Row:
        nonlocal n
        assert request == {"action": "status", "pulse_preview": True}
        n += 1
        state: Row = idle_sample(NS + n * 50 * MS)
        a: Row = state["source_evidence"]
        if case == "deadline":
            state["sources_ready"] = False
        if case == "starved":
            a["period_s"] = 0.101
        if case == "frozen":
            a["info"]["source"] = NS
        if n == 3:
            if case == "progress":
                state["sources_ready"] = False
            if case == "owner":
                state["manual_owner"] = "pad"
            if case == "latched":
                state["estop"] = True
            if case == "direction":
                state["firmware_direction"] = "reverse"
            if case == "generation":
                state["generation"] += 1
            if case == "duplicate":
                a["electrical"]["2"]["count"] = 2
            if case == "writer":
                a["electrical"]["3"]["gid"] = "a" * 32
            if case == "stale":
                a["electrical"]["4"]["age_ns"] = 250 * MS
            if case == "trip":
                a["checks"] = [(4, [0.1, 0.18, 0, True])]
        return state

    timer: Mock = Mock()
    timer.time_ns.side_effect = lambda: NS + n * 50 * MS
    timer.monotonic.side_effect = lambda: 1 + n * 0.05
    monkeypatch.setattr(train, "time", timer)
    monkeypatch.setattr(train, "send", query)
    log: Row = {}
    if case == "progress":
        train.preflight(tmp_path, idle_sample(NS), Mock(), log, STOPS)
        assert n == 14 and len(log["samples"]) == n
    elif case in ("deadline", "frozen", "starved"):
        with pytest.raises(TimeoutError):
            train.preflight(tmp_path, idle_sample(NS), Mock(), log, STOPS)
        assert n == 60
    else:
        with pytest.raises((ValueError, RuntimeError)):
            train.preflight(tmp_path, idle_sample(NS), Mock(), log, STOPS)
        assert n == 3


@pytest.mark.parametrize("loss", ["conductor", "info", "identity"])
def test_final_refusal(
    installation: Path, monkeypatch: pytest.MonkeyPatch, loss: str
) -> None:
    """Full resident sequence with an inert transport and no possible launch."""
    from contextlib import nullcontext

    from oasis_control.cli import resident
    from oasis_control.cli import train
    from oasis_control.train.experiment import preview

    key: str = "drive-j1-reverse-59-150-trial"
    route: Row = cruise.itinerary(installation, key)
    plan: Row = preview(route, {"equipment": PROFILE["equipment"]})
    plan["digest"] = cruise.digest(route)
    clock: Mock = Mock()
    t: int = NS
    clock.time_ns.side_effect = lambda: t
    clock.monotonic.side_effect = lambda: t / NS
    calls: list[str] = []

    def query(root: Path, q: Row) -> Row:
        nonlocal t
        action: str = q["action"]
        assert action in ("status", "preview")
        calls.append(action)
        t += 50 * MS
        s: Row = idle_sample(t)
        if action == "preview":
            s.update(
                plan=plan,
                stop_path={
                    "address": "pad",
                    "input_gid": "a",
                    "scan_gid": "b",
                    "connections": 1,
                    "source_ns": t,
                    "session": 0,
                    "deadline": t / NS + 0.2,
                },
            )
            if (root / "operation.pending").exists():
                if loss == "identity":
                    s["source_evidence"]["image"]["gid"] = "a" * 32
                else:
                    s.update(
                        sources_ready=False,
                        electrical_ready=loss == "info",
                        camera_age=0.178,
                    )
                    s["source_evidence"]["sources_ready"] = False
        return s

    monkeypatch.setattr(train, "time", clock)
    monkeypatch.setattr(resident, "time", clock)
    monkeypatch.setattr(resident, "send", query)
    monkeypatch.setattr(train, "send", query)
    monkeypatch.setattr(train, "check_files", Mock())
    monkeypatch.setattr(resident, "lighting", lambda rec: nullcontext(Mock()))
    confirm: Mock = Mock()
    monkeypatch.setattr(resident, "confirm", confirm)
    launch: Mock = Mock(side_effect=AssertionError("launch forbidden"))
    monkeypatch.setattr(train, "operate", launch)
    peer: Mock = Mock()
    peer.fileno.return_value = -1
    request: Row = {
        "resident": "fixture",
        "operation": key,
        "sent": 1.0,
        "attended": True,
    }
    resident.run_request(installation, peer, request)
    result: Row = resident.Ticket(installation, "fixture", key).read()
    assert result.get("booking") == "not_started", result.get("failure")
    assert result["launch"] == "not_sent" and result["dispatch_attempted"] is False
    proof: Row = json.loads((installation / result["admission"]).read_bytes())
    assert proof["prepared"]["image"]["source"] < proof["final"]["image"]["source"]
    assert calls.count("preview") == 2 and calls[-1] == "preview"
    confirm.assert_called_once()
    launch.assert_not_called()


@pytest.mark.parametrize("fault", ["", "missing", "reorder", "gap", "fault", "age"])
@pytest.mark.parametrize("renew", [False, True])
def test_r01_intake(monkeypatch: pytest.MonkeyPatch, fault: str, renew: bool) -> None:
    """R01 seq 7. A prior 216 ms sample and a fresh 149 ms replacement."""
    wall = 1798440415510542897
    old = 1798440415294557553
    stamp = 1798440415361207960
    x = -21.46298051604
    monkeypatch.setattr(time, "time_ns", lambda: wall)
    owner = Experiment.__new__(Experiment)
    guard = jog.Interlock(
        {"direction": "reverse", "pulse_ms": 150}, PROFILE["policy"], old - 1
    )
    owner.transition = guard
    owner.evidence = Mock(zero_ns=0)
    owner.result = {}
    guard.observe([frame(old, x)], old)
    if fault == "age":
        stamp = wall - 225 * MS - 1
    if fault == "gap":
        stamp = old + 200 * MS + 1
    view = frame(stamp, x)
    s: Row = {"view": view, "camera_progress_ns": wall, "observer": True}
    rows = [] if fault == "missing" else [view]
    if fault == "reorder":
        rows.append(frame(old, x))
    if fault == "fault":
        rows.insert(0, {"kind": "camera_fault", "ns": stamp - 1})
    if fault:
        with pytest.raises(ValueError):
            owner.direction_check(rows, s, renew, 0)
    else:
        assert not owner.direction_check(rows, s, renew, 0)
        assert guard.last == stamp
        assert not guard.selected and not guard.issued
