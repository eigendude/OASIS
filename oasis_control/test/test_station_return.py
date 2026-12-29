# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Isolated Station owner, worker, planner and console. No device access."""

from __future__ import annotations

import json
import sys
import time
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import return_station
from oasis_control.cli import train
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.measurement.support import Row
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train import home
from oasis_control.train import returning
from oasis_control.train.experiment import event_plan
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.supervision import Channel
from oasis_control.train.track import JOINTS

from .test_fixed_departure import exposure
from .test_fixed_departure import state as remote_state
from .test_local_motion import scans
from .test_station_delivery import frame as image


@pytest.fixture(autouse=True)
def synthetic_registration(monkeypatch: pytest.MonkeyPatch) -> None:
    # Preserve the old fixture transform only in the isolated test device
    monkeypatch.setattr(
        home,
        "DOCK",
        home.Registration(
            home.regulation.GEOMETRY,
            home.PROFILE["calibration"]["registration.json"],
            -0.025,
            0.105,
            home.geo.INTERCEPT / 1000,
            home.geo.SCALE,
            0.001,
            home.DEST,
            0.025 * home.geo.SCALE,
        ),
    )


def frame(t: int, x: float | None = None) -> Row:
    return dict(
        image(t, x),
        registration_valid=True,
        panel_survey=home.regulation.GEOMETRY,
        track_survey=home.regulation.GEOMETRY,
    )


@pytest.fixture
def installation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    (tmp_path / "equipment.json").write_text(
        json.dumps({"equipment": home.PROFILE["equipment"]})
    )
    monkeypatch.setattr(cruise, "check_files", Mock())
    monkeypatch.setattr("oasis_control.nodes.station_experiment.check_files", Mock())
    monkeypatch.setattr(cruise, "guard", Mock())
    return tmp_path


def lab(d: str) -> home.Envelope:
    # Deliberately artificial. Counts exercise the test device converter
    pieces: tuple[int, ...] = tuple(range(78))
    return home.Envelope(
        "a" * 64,
        d,
        pieces,
        pieces,
        0.012,
        8.0,
        68,
        59,
        0.125,
        0.09,
        0.155,
        0.05,
        0.08,
        1.8,
        1.0,
        0.4,
        0.01,
        0.04,
        0.10,
        70,
        0.08,
        pieces,
        (home.Outcome(0.05, 1.8, 0.002), home.Outcome(0.05, 1.8, -0.002)),
        True,
        0.014,
        home.installation(),
    )


def test_planner() -> None:
    both: tuple[home.Envelope, ...] = tuple(lab(d) for d in home.DIRECTIONS)
    for s in (
        [j / 1000 for j in JOINTS]
        + [(a + b) / 2000 for a, b in zip(JOINTS, JOINTS[1:])]
        + [-0.001, 0.001, home.LENGTH * 2 + 0.001]
    ):
        loc: Row = {"rear_m": s, "allowance_m": 0.004}
        a, b = home.plan(loc, both)["candidates"]
        assert a["distance_m"] + b["distance_m"] == pytest.approx(home.LENGTH)
        assert a["end_m"] >= s >= b["end_m"]
        assert not (a["eligible"] and b["eligible"])
        assert home.plan(loc, ())["selected"] is None
    loc = {"rear_m": home.DEST + 0.2, "allowance_m": 0.002}
    assert home.plan(loc, both)["selected"]["direction"] == "reverse"
    assert home.plan(loc, (both[0],))["selected"] is None
    assert (
        home.plan(loc, (replace(both[1], maximum_m=0.15, correction_m=0),))["selected"]
        is None
    )
    assert home.plan(loc, (replace(both[1], visible=(0,)),))["selected"] is None
    for x in (JOINTS[50] / 1000 - 0.192, JOINTS[55] / 1000, JOINTS[56] / 1000 + 0.034):
        assert not home.plan(dict(loc, rear_m=x), both)["selected"]
    with pytest.raises(ValueError):
        replace(both[1], delay_s=float("nan"))
    assert home.axle(0.04) == pytest.approx(0.14547184)


def test_cutoff() -> None:
    e: home.Envelope = replace(lab("forward"), ceiling_m_s=0.34, observation_s=0.2)
    r: Row = home.predict(e, 0.2, 0.25, 0.04, 0.005, 0.01, 0.25)
    assert r["slow"] and not r["cut"]
    assert r["stop_m"] == pytest.approx(0.25 * (0.04 + 0.05) + 0.25**2 / 3.6)
    assert home.predict(e, 0.005, 0.3, 0.17, 0.01, 0.02, 0.3)["margin_m"] < 0
    with pytest.raises(ValueError):
        home.predict(e, 0.05, 0.1, 0.201, 0.001, 0.01, 0.1)


def test_no_authority(installation: Path) -> None:
    assert not home.REVIEWED
    for name in ("forward", "reverse"):
        with pytest.raises(ValueError, match="commissioned"):
            cruise.itinerary(installation, f"drive-station-{name}-dock")
    with pytest.raises(ValueError):
        event_plan({"drive": {}, "route": [0, 59, 0, 59, 0], "seconds": 7}, {}, [])


@pytest.mark.parametrize(
    "x,ready", [(40, True), (18, True), (62, True), (-20, False), (90, False)]
)
def test_passive(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, x: int, ready: bool
) -> None:
    now: int = NS

    def status(root: Path, msg: Row) -> Row:
        nonlocal now
        assert msg["action"] == "status"
        now += 70_000_000
        return {
            "phase": "idle",
            "estop": False,
            "pending": False,
            "autonomous": False,
            "park": False,
            "cruise": False,
            "manual_owner": "",
            "fault": "",
            "ff": [0, 0],
            "endpoint": True,
            "programmed": 0,
            "tap_v": [0, 0],
            "volts": 0,
            "duty": 0,
            "adc_age": 0.02,
            "feed_age": 0.02,
            "feed": {"alarm": False},
            "observer": True,
            "view": frame(now - 100_000_000, x),
            "sources_ready": True,
            "camera_progress_ns": now,
        }

    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(train, "send", status)
    monkeypatch.setattr(return_station, "send", status)
    monkeypatch.setattr(return_station, "check_files", Mock())
    result: Row = return_station.inspect(tmp_path)
    assert result["ready"] is ready and result["motion"] == "Station rest"
    assert len(result["rest_exposures"]) == 6
    if ready:
        assert result["rear_m"] == pytest.approx(home.registration().rear(x / 1000))
    assert len(result["candidates"]) == 2
    monkeypatch.setattr(attend, "station_read", lambda name: result)
    monkeypatch.setattr(attend, "identify", Mock(side_effect=AssertionError))
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    (tmp_path / "train-tools").mkdir()
    (tmp_path / "train-tools/fleet.py").touch()
    monkeypatch.setattr(sys, "argv", ["train.sh", "preview-station"])
    attend.main()
    monkeypatch.setattr(sys, "argv", ["train.sh", "station"])
    if ready:
        attend.main()
    else:
        with pytest.raises(SystemExit, match="uncommissioned"):
            attend.main()
    monkeypatch.setattr(sys, "argv", ["train.sh", "preview-station", "--pwm", "59"])
    with pytest.raises(SystemExit):
        attend.main()


@pytest.mark.parametrize(
    "case",
    [
        "forward",
        "reverse",
        "wrong",
        "stall",
        "B",
        "stop",
        "pickup",
        "supervision",
        "camera",
        "correction",
    ],
)
def test_mission(
    installation: Path, monkeypatch: pytest.MonkeyPatch, case: str
) -> None:
    now: int = 100 * NS
    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(time, "time", lambda: now / NS)
    monkeypatch.setattr(time, "monotonic", lambda: now / NS)
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    monkeypatch.setattr(StationInput, "supervisor", property(lambda s: "pad"))
    monkeypatch.setattr(StationManager, "single_writer", property(lambda s: True))
    monkeypatch.setattr(home, "REVIEWED", tuple(lab(d) for d in home.DIRECTIONS))
    node: ConductorManagerNode = ConductorManagerNode()
    pad: StationInput = node._station_input
    m: StationManager = node._station_manager
    pad.initialize()
    m.enable_snapshots()
    ch: Channel = Channel(101, "pad", b"x", b"y", (), now, 100, 100.2)
    monkeypatch.setattr(pad, "stop_path", lambda sid: ch)
    monkeypatch.setattr(pad, "_channel_live", lambda: ch.alive(now / NS, now))
    owner: Experiment = Experiment(installation, pad, m)
    reverse: bool = case != "forward"
    x: float = -16.0 if reverse else 96.0
    key: str = returning.key(
        {"direction": "reverse" if reverse else "forward", "slow": True}
    )
    request: Row = cruise.itinerary(installation, key)
    worker: Operation = Operation(request)
    rid: str = "a" * 32
    (installation / "101").mkdir()
    msg: Row = {"action": "preview", "drive": key, "digest": cruise.digest(request)}
    visits: list[int] = []
    phases: list[str] = []
    was: int = 0
    for i in range(250):
        now += 50_000_000
        count: int = (
            round(abs(m.motor_duty_cycle) * 1023 - 0.5) if m.motor_duty_cycle else 0
        )
        if not (count and case == "supervision"):
            ch.advance(now / NS, now, now)
        pin: bool = pad._lease_reverse
        if count:
            if not was:
                visits.append(-count if pin else count)
            if case == "B":
                pad.protect()
            if case == "stop":
                msg = {"action": "stop"}
            if case != "stall":
                x += (1 if pin else -1) * (-1 if case == "wrong" else 1) * 3.2
        if was and not count and case == "correction" and len(visits) == 1:
            x = 72.0
        was = count
        rows: list[Row] = scans(now, count, pin)
        if count and case == "pickup":
            rows[0].update(v=0, tap_v=[0, 0])
        view: Row = frame(now - 1_000_000, None if count and case == "camera" else x)
        rows.append(view)
        state: Row = {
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
            "sources_ready": True,
        }
        msg["sent"] = now / NS
        reply: Row = owner.tick(
            msg, state, {"overflow": False, "rows": rows}, [], now / NS
        )
        if not i:
            plan: Row = reply["plan"]
            assert not plan["issues"]
            (installation / "operation.pending").write_text(
                json.dumps(
                    {
                        "session": 101,
                        "resident": rid,
                        "supervision": "dualsense",
                        "digest": msg["digest"],
                        "reserved_s": request["seconds"] + 1,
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
                clear=request["topology"],
                recording="operational",
                pre_roll_s=0,
            )
            continue
        if not owner.trace:
            break
        if owner.result["phase"] == "withdrawal":
            msg = {"action": "status", "session": 101}
            continue
        decision: Row = worker.step(
            {**state, **reply, **owner.result}, now + 1, now + 1
        )
        phases.append(decision.get("mission", {}).get("phase", ""))
        msg = dict(
            decision, action="renew", leg="return", decision_ns=now + 1, session=101
        )
    assert not pad.leased and not m.motor_duty_cycle and not owner.trace
    assert visits and len(visits) <= 2, owner.result["reason"]
    if case in ("forward", "reverse", "correction"):
        assert owner.result["reason"] == "completed", owner.result["reason"]
        assert owner.result["zero_ns"] > owner.result["stop_ns"]
        assert worker.terminal and "docking" in phases and 15 <= x <= 65
        assert visits == (
            [-59, 59] if case == "correction" else [-59] if reverse else [59]
        )
    else:
        assert len(visits) == 1 and owner.result["reason"] != "completed"


@pytest.mark.parametrize("direction", home.DIRECTIONS)
def test_distributed_return(
    installation: Path, monkeypatch: pytest.MonkeyPatch, direction: str
) -> None:
    e: home.Envelope = replace(lab(direction), error_m=0.022)
    monkeypatch.setattr(home, "REVIEWED", (e,))
    d: departure.Direct = departure.Direct()
    d.single = True
    d.until = 30 * NS
    x: float = home.DEST - e.sign * 0.53
    for i in range(12):
        t: int = NS + i * 100_000_000
        d.receive(exposure(t, 2, x), t, i, b"exact")
    req: Row = cruise.itinerary(installation, f"drive-station-{direction}-run")
    op: Operation = Operation(req)
    assert op.mission
    phases: set[str] = set()
    confirmed: int = t
    for k in range(200):
        t += 50_000_000
        pwm: int = op.route[op.index]
        v: float = e.sign * (
            {e.run_pwm: e.run_m_s, e.dock_pwm: e.dock_m_s, 0: 0.0}[pwm]
        )
        x += v * 0.05
        d.receive(exposure(t, 2, x), t, k + 12, b"exact")
        s: Row = remote_state(d, t, x, v)
        s["fused"]["covariance"] = [1e-6, 0, 0, 1e-6]
        panel: float = 40 + 1000 * (home.DEST - x) / home.geo.SCALE
        view: Row = frame(t, panel if -25 <= panel <= 105 else None)
        s.update(
            index=op.index,
            pwm=pwm,
            programmed=e.sign * pwm,
            confirmed_ns=confirmed,
            phase="run",
            estop=False,
            drive=req["drive"],
            observer=True,
            fault="",
            sources_ready=True,
            transition="ready",
            selected_ns=NS,
            volts=e.sign * 3 if pwm else 0,
            zero_ns=t if not pwm else 0,
            tap_v=[0, 0],
            duty=pwm,
            firmware_direction=direction,
            inputs=[view],
            view=view,
            camera_progress_ns=t,
        )
        out: Row = op.step(s, t, t)
        assert "withdraw" not in out, (out, k)
        phases.add(out["mission"]["phase"])
        if "requested" in out:
            confirmed = t + 20_000_000
        if op.terminal:
            break
    assert op.terminal and op.mission.endpoint is not None
    assert {
        "returning",
        "decelerating",
        "approaching",
        "docking",
        "verifying rest",
    } <= phases
    assert abs(op.mission.endpoint - home.TARGET) <= home.registration().half


def test_attended_console(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    selected: Row = {
        "eligible": True,
        "direction": "reverse",
        "distance_m": 0.2,
        "revision": "a" * 64,
        "slow": False,
    }
    record: Row = {
        "ready": True,
        "station": True,
        "phase": "planned",
        "operation": returning.key(selected),
        "selected": selected,
        "envelope": selected["revision"],
        "stop_path": "B",
        "rationale": "reviewed",
        "digest": "b" * 64,
        "generation": 1,
    }
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    (tmp_path / "train-tools").mkdir()
    (tmp_path / "train-tools/fleet.py").touch()
    monkeypatch.setattr(sys, "argv", ["train.sh", "station"])
    monkeypatch.setattr(attend, "station_read", lambda name: record)
    actions: list[str] = []
    monkeypatch.setattr(
        attend, "coordinate", lambda action, key: actions.append(action)
    )
    monitor: Mock = Mock()
    monkeypatch.setattr(attend, "monitor", monitor)
    attend.main()
    assert actions == ["claim", "check"]
    command, key, path, preview = monitor.call_args.args
    assert preview == record and json.loads(path.read_bytes())["key"] == key
    assert f"station --route drive-station-reverse-run --resident {key}" in command[-1]
    assert f"--train-owner {key}" in command[-1]


def test_withheld_and_mismatched_registration(monkeypatch: pytest.MonkeyPatch) -> None:
    e: home.Envelope = lab("forward")
    view: Row = frame(NS, 40)
    for changed in (
        {"track_survey": "x"},
        {"panel_survey": "x"},
        {"registration_valid": False},
        {"withdrawn": True},
        {"provisional": True},
        {"clear": True},
    ):
        with pytest.raises(ValueError):
            home.stripe(dict(view, **changed), NS)
    with pytest.raises(ValueError):
        home.stripe(image(NS, 40), NS)
    monkeypatch.setattr(home, "DOCK", None)
    with pytest.raises(ValueError, match="withheld"):
        home.pose({"view": view}, NS)
    with pytest.raises(ValueError, match="withheld"):
        home.profile("forward", (e,))
    assert home.plan({"rear_m": 0.1, "allowance_m": 0.002}, ())["target_m"] is None


def test_registration_binding_and_boundary(monkeypatch: pytest.MonkeyPatch) -> None:
    e: home.Envelope = lab("reverse")
    first: home.Registration = home.registration()
    new: home.Registration = replace(first, goal=0.176, tolerance=0.025)
    monkeypatch.setattr(home, "DOCK", new)
    assert new.target != first.target
    assert new.rear(new.target) == pytest.approx(0.176)
    assert not new.inside(new.target + new.half, 0.002)
    with pytest.raises(ValueError, match="installation"):
        home.profile("reverse", (e,))
    with pytest.raises(ValueError):
        replace(new, shared=new.tolerance)
    with pytest.raises(ValueError):
        replace(new, survey="x")
    with pytest.raises(ValueError):
        replace(new, scale=0)
    assert home.pose({"view": frame(NS, new.target * 1000)}, NS)[
        "rear_m"
    ] == pytest.approx(0.176)


def test_correction_and_pickup() -> None:
    e: home.Envelope = lab("forward")
    origin: Row = home.pose({"view": frame(NS, 72)}, NS)
    assert home.candidate(origin, "forward", e, correction=True)["eligible"]
    bad: home.Envelope = replace(e, outcomes=(home.Outcome(0.05, 1.8, 0.048),))
    plan: Row = home.candidate(origin, "forward", bad, correction=True)
    assert "No resolved correction benefit" in plan["reasons"]
    assert not plan["eligible"] and plan["move_upper_rms_m"] > plan["hold_lower_m"]
    assert not home.candidate(origin, "forward", replace(e, pickup=(0,)))["eligible"]
    for x in (40, 65, 66):
        assert not home.plan(
            home.pose({"view": frame(NS, x)}, NS), (e,), correction=True
        )["selected"]
    with pytest.raises(ValueError):
        home.plan(origin, (e, e))
    with pytest.raises(ValueError):
        replace(e, outcomes=())
    with pytest.raises(ValueError):
        replace(e, outcomes=(home.Outcome(0.1, 1.8, 0),))


def test_handoff_and_timing() -> None:
    for d in home.DIRECTIONS:
        e: home.Envelope = lab(d)
        pos: Row = {"rear_m": home.DEST - e.sign * 0.8, "allowance_m": 0.004}
        path: Row = home.candidate(pos, d, e)
        assert path["eligible"]
        assert len(path["contact_pieces"]) == 4
        assert (77 if e.sign > 0 else 4) in path["pieces"]
        assert not home.candidate(pos, d, replace(e, distributed=False))["eligible"]
        assert not home.candidate(pos, d, replace(e, visible=(1,)))["eligible"]
        paired: home.Envelope = replace(
            e,
            outcomes=(home.Outcome(0.03, 2.0, 0.001), home.Outcome(0.07, 3.0, -0.001)),
        )
        result: Row = home.predict(paired, 0.1, 0.09, 0.04, 0.005, 0.001, 0.1)
        assert result["stop_m"] == pytest.approx(
            0.09 * (0.04 + 0.05) + 0.09**2 * (1 / 4 + 1 / 6) / 2
        )
        assert result["next_margin_m"] < result["margin_m"]
        assert result["wait_minimum_mean_square_gain_m2"] > 0
        assert result["cut_minimum_mean_square_gain_m2"] < 0
        # Wait wins nominally by a small amount inside the shared error.
        near: float = result["stop_m"] + 0.09 * e.observation_s / 2 + 0.001
        ambiguous: Row = home.predict(paired, near, 0.09, 0.04, 0.005, 0.001, 0.1)
        assert ambiguous["cut_rms_m"] > ambiguous["wait_rms_m"]
        assert ambiguous["wait_minimum_mean_square_gain_m2"] < 0
        assert ambiguous["cut"]
        assert result["slow"]
        assert home.predict(e, 0.005, 0.09, 0.04, 0.005, 0.001, 0.1)["cut"]


def test_final_rest_uses_every_exposure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    now: int = NS
    bad: int = 2

    def status(root: Path, msg: Row) -> Row:
        nonlocal now, bad
        now += 70_000_000
        bad -= 1
        return {
            "view": frame(now, 63 if bad == 0 else 61),
            "observer": True,
            "camera_progress_ns": now,
            "zero_ns": 1,
            "stop_ns": 0,
        }

    monkeypatch.setattr(train, "idle", Mock())
    monkeypatch.setattr(train, "send", status)
    monkeypatch.setattr(time, "time_ns", lambda: now)
    policy: Row = dict(home.POLICY, station_installation=home.installation())
    with pytest.raises(RuntimeError, match="Invalid rest"):
        train.verify(tmp_path, policy, 101)


def test_slow_before_loss_of_stopping_authority() -> None:
    e: home.Envelope = replace(
        lab("forward"),
        ceiling_m_s=0.40,
        run_m_s=0.265,
        dock_m_s=0.095,
        delay_bound_s=0.095,
        observation_s=0.20,
        slowdown_m_s2=0.32,
        acceleration_m_s2=0.45,
        coast_m_s2=0.26,
    )
    # With high acceleration and slow coast the next cutoff may arrive
    # before the nominal run-to-dock speed reduction distance
    early: Row = home.predict(e, 0.602, 0.24, 0.031, 0.005, 0.02, 0.265)
    late: Row = home.predict(e, 0.414, 0.249, 0.036, 0.005, 0.02, 0.265)
    assert early["slow"] and not early["cut"]
    assert late["slow"] and late["cut"] and late["next_margin_m"] < 0
    local: Row = home.candidate(home.pose({"view": frame(NS, 100)}, NS), "forward", e)
    assert not local["eligible"]
    assert any("before cutoff" in reason for reason in local["reasons"])


def test_invalid_registration_never_reaches_prepare(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(home, "DOCK", None)
    monkeypatch.setattr(train, "prepare", Mock(side_effect=AssertionError))
    monkeypatch.setattr(train, "survey", lambda root: {"view": frame(NS, 40)})
    result: Row = return_station.inspect(tmp_path)
    assert result["ready"] is False and result["target_m"] is None
    assert "withheld" in result["blocked"]


def test_rest_receipt(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Count exposures once, bind one zero, retain missing and measured fits."""
    now: int = NS
    mode: str = "valid"
    i: int = 0

    def status(root: Path, msg: Row) -> Row:
        nonlocal now, i
        i += 1
        if i != 2:
            now += 70_000_000
        v: Row = frame(now, 40)
        if i >= 3 or mode == "conflict" and i == 2:
            v["cov"] = [1e-6]
        return {
            "view": v,
            "observer": True,
            "camera_progress_ns": now,
            "zero_ns": 2 if mode == "zero" and i >= 3 else 1,
            "stop_ns": 0,
        }

    monkeypatch.setattr(train, "idle", Mock())
    monkeypatch.setattr(train, "send", status)
    monkeypatch.setattr(time, "time_ns", lambda: now)
    policy: Row = dict(home.POLICY, station_installation=home.installation())
    proof: Row = {}
    assert train.verify(tmp_path, policy, 101, evidence=proof) == 40
    assert proof["zero_ns"] == 1 and i == 7
    rows: list[Row] = proof["rest_exposures"]
    assert len(rows) == 6 and "cov" not in rows[0]["view"]
    assert rows[0]["stripe_radius_m"] == 0.002
    assert rows[-1]["stripe_radius_m"] == 0.003
    assert rows[-1]["view"]["ns"] == now
    for mode in ("conflict", "zero"):
        i = 0
        proof.clear()
        with pytest.raises(RuntimeError):
            train.verify(tmp_path, policy, 101, evidence=proof)
        assert not proof


def test_full_stripe_support() -> None:
    """An in-band center cannot establish a direct fit outside the branch."""
    for x in (-24, 104):
        with pytest.raises(ValueError, match="reviewed branch"):
            home.stripe(frame(NS, x), NS)
