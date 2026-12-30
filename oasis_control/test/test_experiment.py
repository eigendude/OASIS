################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise the station owner with an isolated clock and mock D4/D5."""

from __future__ import annotations

import hashlib
import json
import struct
import time
from pathlib import Path

import pytest

from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import check_branch
from oasis_control.train.experiment import duty
from oasis_control.train.experiment import preview
from oasis_control.train.programmed import programmed


EQUIPMENT: Row = {"equipment": "fixture"}
STOPS: Row = {
    "irms": IRMS,
    "branch_a": 0.175,
    "branch_v": 10.0,
    "rail_v": 3.7,
    "idle_rms_v": 0.5,
    "idle_after_s": 0.3,
    "supply_v": [11, 13],
    "bandgap": [210, 250],
    "reference_fraction": 0.03,
}
REQUEST: Row = {
    **EQUIPMENT,
    "basis": "mock load",
    "topology": "fixture",
    "stops": STOPS,
    "steps": [[0, 1000], [61, 1000], [0, 1000]],
}


def test_plan() -> None:
    for p in range(150):
        assert int(struct.unpack("<f", struct.pack("<f", duty(p)))[0] * 1023) == p
    plan: Row = preview(REQUEST, EQUIPMENT)
    assert not plan["issues"]
    assert len(plan["commands"]) == 3 and plan["positive_s"] == 1.0
    for invalid in (-1, 255):
        assert preview(
            {**REQUEST, "steps": [[0, 1000], [invalid, 1000], [0, 1000]]}, EQUIPMENT
        )["issues"]
    assert preview(REQUEST, {**EQUIPMENT, "max_amps": 0.1})["issues"]
    assert preview(REQUEST, {"equipment": "other"})["issues"]
    with pytest.raises(ValueError):
        preview({**REQUEST, "steps": [[0, 1000], [True, 1000], [0, 1000]]}, EQUIPMENT)


def batch(ns: int, p: int = 0) -> list[Row]:
    state: int = 0x4B00 + p if p else 769
    timer: int = 0x2300 + p if p else 769
    v: float = 2.6 if p else 0
    raw: tuple[int, ...] = (
        *divmod(ns // 1000, 1000000),
        0,
        0,
        0,
        1300,
        3000,
        10,
        240,
        state,
        timer,
        0,
        0,
        0,
        1160,
        1935 if p else 0,
        0,
        210 if p else 0,
        1160,
        2,
        0,
        0,
    )
    rows: list[Row] = [
        {
            "kind": "uno",
            "ns": ns,
            "quality": "ok",
            "snapshot": raw,
            "pwm": programmed(state, timer),
            "supply_v": 12.12,
            "supply_typical_v": 0.036,
            "lsb_v": [0.014, 0.014, 0.018],
            "v": v,
            "tap_v": [0, v],
            "omission_v": 0.02,
            "firmware_reported": True,
        }
    ]
    for key in ("raw", "filtered"):
        rows.append(
            {
                "kind": key,
                "ns": ns,
                "quality": "ok",
                "irms": IRMS,
                "values": [0.2, 0.2, 0.12, 0.05, -0.08, 0],
            }
        )
    return rows


def test_support() -> None:
    for k in (0, 1, 4, 5):
        for reading in (
            (0.0, 0.0, 0.0, False),
            (0.0, 0.18, 0.0, True),
            (float("nan"), 0.0, 0.0, True),
        ):
            with pytest.raises(ValueError):
                check_branch(k, reading, STOPS)
    ns: int = 1000000000
    e: Evidence = Evidence(STOPS)
    e.check(batch(ns), ns)
    e.fresh(ns)
    with pytest.raises(ValueError):
        e.fresh(ns + 250000000)
    with pytest.raises(ValueError):
        e.check(batch(ns), ns)
    with pytest.raises(ValueError):
        e.check(batch(ns - 1000), ns)
    with pytest.raises(ValueError):
        e.check(batch(ns + 80000000), ns + 80000000)
    e = Evidence(STOPS)
    e.check(batch(ns)[:2], ns)
    with pytest.raises(ValueError):
        e.fresh(ns)
    with pytest.raises(ValueError):
        e.check([], ns + 250000000)
    bad: list[Row] = batch(ns)
    bad[1]["values"][0] = 7.8
    with pytest.raises(ValueError, match="idle RMS"):
        Evidence(STOPS).check(bad, ns)
    Evidence({**STOPS, "idle_rms_v": None}).check(bad, ns)
    with pytest.raises(ValueError, match="Timer0"):
        Evidence(STOPS).check(batch(ns, 61), ns)


@pytest.mark.parametrize(
    "case",
    [
        "event",
        "event_trip",
        "event_camera",
        "event_skip",
        "complete",
        "boundary",
        "discovery_stop",
        "resident_takeover",
        "resident_stale_event",
        "resident_unknown",
        "resident_channel",
        "resident_B",
        "boundary_loss",
        "boundary_fault",
        "first",
        "split",
        "client",
        "cancel",
        "fault",
        "reader",
        "reader_stop",
        "gap",
        "overload",
        "wrong",
        "authority",
        "exception",
        "shutdown",
        "observe",
    ],
)
def test_operation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: str) -> None:
    now: int = 100000000000
    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(time, "time", lambda: now / 1e9)
    monkeypatch.setattr(time, "monotonic", lambda: now / 1e9)
    monkeypatch.setenv("OASIS_STATION_DIR", str(tmp_path))
    monkeypatch.setattr(StationInput, "supervisor", property(lambda s: "pad"))
    monkeypatch.setattr(StationManager, "single_writer", property(lambda s: True))
    node: ConductorManagerNode = ConductorManagerNode()
    station: StationInput = node._station_input
    m: StationManager = node._station_manager
    station.initialize()
    m.enable_snapshots()
    e: Experiment = Experiment(tmp_path, station, m)
    (tmp_path / "equipment.json").write_text(json.dumps(EQUIPMENT))
    event: bool = case.startswith("event")
    staged: Row = dict(REQUEST)
    if event:
        del staged["steps"]
        staged.update(route=[0, 61, 64, 61, 0], seconds=420)
    data: bytes = json.dumps(staged).encode()
    digest: str = hashlib.sha256(data).hexdigest()
    path: Path = tmp_path / "plans" / (digest + ".json")
    path.parent.mkdir()
    path.write_bytes(data)
    path.chmod(0o400)
    (tmp_path / "101").mkdir()
    state: Row = {
        "camera_age": 0.14,
        "observer": True,
        "supervisor": "pad",
        "manual_owner": "",
        "estop": False,
        "endpoint": True,
        "fault": "",
        "programmed": 0,
        "missed_batches": 0,
        "duty": 0,
        "autonomous": False,
    }

    def tick(msg: Row, p: int = 0) -> Row:
        state["view"] = {"ns": now - 140000000, "pipeline_valid": True}
        state["camera_progress_ns"] = (
            now if not (p and case == "event_camera") else now - 500000000
        )
        b: Row = {"rows": batch(now, p), "overflow": False}
        if msg.get("action") == "run" and case == "first":
            older: Row = batch(now - 40000000)[0]
            older["supply_v"] = 15
            b["rows"].insert(0, older)
        if msg.get("action") == "run" and case == "split":
            b["rows"].pop()
        return e.tick(msg, state, b, [], now / 1e9)

    request: Row = {"digest": digest, "action": "preview"}
    ready: Row = tick(request)
    plan: Row = ready["plan"]
    if case == "discovery_stop":
        tick({"action": "stop"})
        with pytest.raises(ValueError, match="cancelled"):
            tick(
                {
                    "action": "run",
                    "session": 101,
                    "sent": 100.0,
                    "supervisor": "pad",
                    "generation": ready["generation"],
                }
            )
        assert not station.leased and not e.trace
        return
    assert not plan["issues"] and not station.leased
    tick(
        {
            **request,
            "action": "observe" if case == "observe" else "run",
            "plan": plan,
            "mode": "event" if event else "sequence",
            "supervisor": "pad",
            "generation": ready["generation"],
            "session": 101,
            "sent": 100.0,
            "seconds": 1,
            "clear": "fixture",
            "reader": 100.0,
        }
    )
    seen: bool = False
    for i in range(1, 110):
        now = 100000000000 + i * 40000000
        # A redundant write has only 100 us left before the visit ends
        near: bool = i == 50 and case.startswith("boundary")
        if near:
            now -= 100000
        p: int = int(m.motor_duty_cycle * 1023)
        msg: Row = {
            "action": "renew",
            "session": 101,
            "sent": now / 1e9,
            "reader": now / 1e9,
        }
        if event:
            msg["index"] = (
                0 if i < 4 else 1 if i < 12 else 2 if i < 20 else 3 if i < 35 else 4
            )
            if p and case == "event_trip":
                msg["withdraw"] = "stop now"
            if p and case == "event_skip":
                msg["index"] = 0
        if p:
            assert p == 61 or event and p == 64
            seen = True
            if case.startswith("resident_"):
                # Test the callback-to-journal boundary after the last write.
                e.resident = True
                station.release()
                if case == "resident_channel":
                    station.channel_fault = True
                if case == "resident_B":
                    station.protect()
                if case != "resident_unknown":
                    station.input_events = [
                        {
                            "session": 100 if case == "resident_stale_event" else 101,
                            "cause": "manual_takeover",
                        }
                    ]
            if case == "cancel":
                msg = {"action": "stop"}
            if case == "fault":
                state["fault"] = "FF1"
            if case == "client":
                msg = {}
            if case == "reader_stop":
                msg = {"action": "stop", "failed": True}
            if case == "reader":
                msg["reader"] -= 1
            if case == "wrong":
                p = 64
            if case == "gap":
                now += 70000000
            if case == "authority":
                state["endpoint"] = False
            if case == "overload":
                m.branch_checks.extend(
                    [(4, (3.0, 0.30, 0.0, True)), (4, (3.0, 0.1, 0.0, True))]
                )
            if case == "shutdown":
                e.close()
                break
            if case == "exception":

                def fail(v: float, reverse: bool, *, renew: bool = False) -> None:
                    if v:
                        raise RuntimeError("publication failed")
                    StationManager.set_motor_pwm(m, v, reverse, renew=renew)

                monkeypatch.setattr(m, "set_motor_pwm", fail)
        if near:

            def delayed(value: float, deadline: float) -> float:
                nonlocal now
                now += 200000
                return StationInput.dispatch(station, value, deadline)

            monkeypatch.setattr(station, "dispatch", delayed)
            assert e.active and p and e.active.previous
            previous: float = e.active.previous
            if case == "boundary_loss":
                monkeypatch.setattr(StationInput, "supervisor", property(lambda s: ""))
            if case == "boundary_fault":
                state["fault"] = "FF2"
        tick(msg, p)
        if near:
            monkeypatch.setattr(
                station, "dispatch", StationInput.dispatch.__get__(station)
            )
            if case == "boundary":
                assert e.active and e.active.previous == previous
                assert station.leased and not station.estop
            else:
                assert station.estop and not station.leased and not m.motor_duty_cycle
    assert seen == (case not in ("observe", "first"))
    assert not e.trace and not m.motor_duty_cycle and not station.leased
    if case.startswith("resident_"):
        receipts = [
            json.loads(line)
            for line in (tmp_path / "101/owner.jsonl").read_text().splitlines()
        ]
        causes = [
            r["controller_events"] for r in receipts if r.get("controller_events")
        ]
        assert len(causes) == (0 if case == "resident_unknown" else 1)
        assert (
            e.result["reason"]
            == {
                "resident_takeover": "manual takeover",
                "resident_stale_event": "Unexpected resident lease loss",
                "resident_unknown": "Unexpected resident lease loss",
                "resident_channel": "DualSense stop channel lost",
                "resident_B": "B emergency stop",
            }[case]
        )
        assert station.estop == e.result["protected"] == (case != "resident_takeover")
        assert e.result["zero_ns"]
        return
    if case in (
        "event",
        "event_camera",
        "complete",
        "boundary",
        "observe",
        "cancel",
        "split",
    ):
        assert not station.estop and e.result["zero_ns"]
    else:
        assert station.estop and (tmp_path / "estop").exists()
        if case == "reader_stop":
            assert e.result["reason"] == "capture client failure"


def test_reference_support() -> None:
    ns: int = 1000000000
    e: Evidence = Evidence(STOPS)
    for code in (665, 672, 680):
        row: Row = batch(ns)[0]
        row["supply_v"] = code * row["supply_typical_v"] / 2
        e.check([row], ns)
        ns += 40000000
    for key, value in (
        ("supply_v", 13.1),
        ("supply_v", 10.9),
        ("supply_v", None),
        ("supply_typical_v", None),
        ("supply_v", float("nan")),
        ("v", 3.71),
    ):
        row = batch(ns)[0]
        row[key] = value
        with pytest.raises(ValueError):
            e.check([row], ns)
        ns += 40000000
    for index, number in ((8, 0), (8, 231), (8, 260), (13, 1023), (17, 1023), (19, 0)):
        row = batch(ns)[0]
        row["snapshot"] = list(row["snapshot"])
        row["snapshot"][index] = number
        with pytest.raises(ValueError):
            e.check([row], ns)
        ns += 40000000


def test_study_is_explicit() -> None:
    with pytest.raises(ValueError):
        preview({**REQUEST, "stops": {**STOPS, "branch_a": float("nan")}}, EQUIPMENT)
    reading: tuple[float, float, float, bool] = (1, 0.15, 0, True)
    check_branch(4, reading, STOPS)
    with pytest.raises(ValueError, match="study stop"):
        check_branch(4, reading, {**STOPS, "branch_a": 0.14})
    assert "branch_a" not in preview(REQUEST, EQUIPMENT)["limits"]


def test_recording_lead() -> None:
    from oasis_control.cli.station_electrical import ready

    msg: Row = {"action": "run", "supervisor": "pad", "generation": 4}
    state: Row = {
        "supervisor": "pad",
        "generation": 4,
        "endpoint": True,
        "pending": False,
        "fault": "",
        "manual_owner": "",
        "autonomous": False,
        "estop": False,
        "duty": 0.0,
        "programmed": 0,
    }
    assert not ready(msg, state, 10.0, 10.1, 10.2)
    assert ready(msg, state, 10.1, 10.2, 10.2)
    assert not ready(msg, state, 10.1, 11.0, 10.2)
    for k, v in {
        "supervisor": "other",
        "generation": 5,
        "endpoint": False,
        "pending": True,
        "fault": "FF1",
        "estop": True,
        "manual_owner": "pad",
        "autonomous": True,
        "duty": 0.01,
        "programmed": 1,
    }.items():
        with pytest.raises(RuntimeError):
            ready(msg, {**state, k: v}, 10.0, 10.1, 10.2)
    assert ready({"action": "observe"}, {}, 10.0, 10.1, 10.1)


def test_native_heartbeat() -> None:
    import socket
    import struct

    from oasis_control.cli.station_electrical import heartbeat

    read, write = socket.socketpair(type=socket.SOCK_DGRAM)
    with read, write:
        read.setblocking(False)
        assert heartbeat(read, 0) == 0
        for stamp in (100, 200):
            write.send(struct.pack("=q", stamp))
        assert heartbeat(read, 0) == 200
        assert heartbeat(read, 200) == 200
        write.send(struct.pack("=q", 99))
        with pytest.raises(RuntimeError):
            heartbeat(read, 200)
        write.send(b"broken")
        with pytest.raises(RuntimeError):
            heartbeat(read, 200)


def test_event_bounds() -> None:
    request: Row = dict(REQUEST)
    del request["steps"]
    for route in ([0, 0, 1, 0], [0, 1, 0, 1, 0], [0, True, 0], [0, 3, 1], [0, 255, 0]):
        with pytest.raises(ValueError):
            preview(dict(request, route=route, seconds=420), EQUIPMENT)
    for seconds in (0, 421, True):
        with pytest.raises(ValueError):
            preview(dict(request, route=[0, 1, 0], seconds=seconds), EQUIPMENT)


def test_separate_capture(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from oasis_control.cli.station_electrical import capture_directory

    monkeypatch.delenv("OASIS_CAPTURE_DIR", raising=False)
    assert capture_directory(tmp_path) == tmp_path
    folder: Path = tmp_path / "capture"
    folder.mkdir(mode=0o700)
    monkeypatch.setenv("OASIS_CAPTURE_DIR", str(folder))
    assert capture_directory(tmp_path) == folder
    folder.chmod(0o755)
    with pytest.raises(PermissionError):
        capture_directory(tmp_path)


@pytest.mark.parametrize("lead", [1, 2])
def test_ordered_meter_handoff(lead: int) -> None:
    # A reader can drain more than one scan before its sibling is polled
    a: int = 1798148382800164584
    b: int = a + 33333333
    follow: int = 3 - lead
    e: Evidence = Evidence(STOPS)
    e.check([batch(a)[lead], batch(b)[lead]], a + 56791888)
    assert "pair" not in e.last
    e.check([batch(a)[follow], batch(b)[follow]], a + 56791888)
    assert e.last["pair"] == b and not e.unmatched
    e = Evidence(STOPS)
    e.check([batch(a)[lead], batch(b)[lead]], b)
    with pytest.raises(ValueError, match="Missing matching meter report"):
        e.check([batch(b)[follow]], b)
    assert "pair" not in e.last


@pytest.mark.parametrize("delay", [0, 100000000, 249999999])
def test_delivery_cannot_extend_source_lease(delay: int) -> None:
    e: Evidence = Evidence(STOPS)
    start: int = 1000000000
    stamp: int = start
    for interval in (0, 55000000, 12000000, 54000000, 13000000):
        stamp += interval
        e.check(batch(stamp), stamp + delay)
        e.fresh(stamp + delay)
        assert e.last["pair"] == stamp
    with pytest.raises(ValueError, match="expired"):
        e.fresh(stamp + 250000000)


@pytest.mark.parametrize("index, gap", [(0, 65001000), (1, 56791888), (2, 66666666)])
def test_actual_missing_scan(index: int, gap: int) -> None:
    e: Evidence = Evidence(STOPS)
    start: int = 1000000000
    e.check(batch(start), start)
    with pytest.raises(ValueError, match=f"gap {gap} ns"):
        e.check([batch(start + gap)[index]], start + gap)


def test_renewal_received_after_worker_deadline() -> None:
    seq: Sequence = Sequence({"request": {}}, 1.0, issued=1.0, previous=1.04)
    with pytest.raises(ValueError, match="Stale client renewal"):
        seq.renew(1.24, 1.25)
    assert seq.issued == 1.0


def test_preview_requires_tagged_limits() -> None:
    old: Row = dict(STOPS)
    del old["irms"]
    for stops in (old, dict(STOPS, irms="other"), dict(STOPS, branch_a=0.35)):
        with pytest.raises(ValueError):
            preview(dict(REQUEST, stops=stops), EQUIPMENT)
    with pytest.raises(ValueError):
        preview(dict(REQUEST, policy={"sum_a": 0.35}), EQUIPMENT)
