################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay the failed 2F.4 departure with isolated ROS and a private booking."""

from __future__ import annotations

import hashlib
import json
import time
from pathlib import Path
from test.test_experiment import EQUIPMENT
from test.test_experiment import STOPS
from test.test_experiment import batch
from test.test_kid_mode import JOYSTICK_ADDRESS
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _trigger
from test.test_operation import MOCK
from test.test_operation import POLICY

import pytest

from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train.observations import Rail
from oasis_control.train.operation import Operation
from oasis_msgs.msg import PeripheralInfo
from oasis_msgs.msg import PeripheralInput
from oasis_msgs.msg import PeripheralScan


# Session 1798001897425437360, owner.jsonl sequences 22–36. All direct
# exposures from the departure decision to failure, ns relative to decision.
# Keep the first exposure before Timer0 confirmation and the original metres.
ORIGIN: float = 0.07486356502290865
REAR: float = 0.07449629120679392
EXPOSURES: tuple[int, ...] = (
    25332294,
    91990997,
    158640941,
    225293145,
    291946238,
    358606219,
    425268034,
    491909904,
    558564442,
)
REQUEST: Row = {
    **MOCK,
    **EQUIPMENT,
    "basis": "isolated departure",
    "topology": "fixture",
    "operation": "departure-fixture",
    "route": [0, 59, 68, 59, 0],
    "seconds": 179,
    "stops": STOPS,
    "calibration": {},
    "equipment_sha256": hashlib.sha256(json.dumps(EQUIPMENT).encode()).hexdigest(),
    "legs": [
        {**MOCK["legs"][0], "hold_s": 1},
        MOCK["legs"][1],
        {**MOCK["legs"][2], "hold_s": 1.5},
        MOCK["legs"][3],
    ],
    "policy": {
        **POLICY,
        "origin_mm": [15, 100],
        "rest_frames": 6,
        "rest_s": 1 / 3,
        "spread_mm": 2,
        "depart_mm": 10,
        "advance_mm": 4,
        "current_pairs": 15,
        "support_s": 0.9,
        "irms": IRMS,
        "sum_a": 0.175,
        "sum_w": -0.15,
    },
}


@pytest.mark.parametrize(
    "case", ["still", "reversal", "partial", "lost", "running", "queued"]
)
def test_classify_departure(case: str) -> None:
    drive: Operation = Operation(REQUEST)
    start: int = 1798001898516433204
    drive.start = start - 10**9
    drive.origin = ORIGIN * 1000
    drive.advance(start)
    if case == "running":
        drive.advance(start)
    rows: list[Row] = [
        {"kind": "station", "ns": start + t, "rear_m": REAR if i else ORIGIN}
        for i, t in enumerate(EXPOSURES)
    ]
    if case == "reversal":
        rows[1]["rear_m"] = ORIGIN + 0.006
    if case == "partial":
        for row in rows:
            row["rear_m"] -= 0.005
    if case == "lost":
        rows[1].pop("rear_m")
    if case == "queued":
        rows.append({"kind": "station", "ns": start + 615000000, "rear_m": 0.09})
    state: Row = {
        "phase": "run",
        "observer": True,
        "estop": False,
        "fault": "",
        "index": drive.index,
        "pwm": drive.route[drive.index],
        "programmed": drive.route[drive.index],
        "confirmed_ns": 1798001898587326000,
    }
    # Deliver in order. A single old batch would itself be stale
    for i, row in enumerate(rows[: len(EXPOSURES)]):
        last: bool = i == len(EXPOSURES) - 1
        state.update(
            inputs=rows[i:] if last else [row],
            view=dict(row, pipeline_valid=True),
            camera_progress_ns=row["ns"],
        )
        decision: Row = drive.step(
            state, 1798001899219125509 if last else row["ns"] + 140000000
        )
        if drive.terminal:
            break
    if case == "still":
        assert decision.get("failure_kind") == "departure_no_motion"
    else:
        assert "failure_kind" not in decision
    if case == "lost":
        decision = drive.step(
            {**state, "inputs": [], "view": {"ns": start + 10**9}}, start + 10**9
        )
        assert "failure_kind" not in decision
    assert drive.terminal and "withdraw" in decision
    with pytest.raises(ValueError):
        drive.step(state, start + 10**9)


@pytest.mark.parametrize(
    "case",
    [
        "still",
        "b_first",
        "b_queued",
        "b_tail",
        "existing",
        "nonneutral",
        "untyped",
        "late",
        "decision_late",
        "stale_pad",
        "fault",
        "new_motion",
        "no_timer",
        "hot_taps",
        "missing_meter",
        "tail_fault",
        "end_nonzero",
        "one_tap",
        "tail_pad_loss",
        "stop_client",
        "publish_failed",
        "runtime_failed",
        "stale_b",
        "tail_motion",
        "tail_missing_rear",
        "tail_pulse_loss",
        "tail_adc_gap",
        "wrong_code",
        "wrong_index",
        "stale_owner",
        "unverified",
        "continuous",
        "lost_attendance",
        "b_waiting",
        "clock_jump",
        "renew_failure",
        "failure_renew",
    ],
)
def test_handoff(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: str) -> None:
    # Isolated 40 ms ticks and timer/feed pairs. Only the direct departure
    # samples and the origin are from the incident
    now: int = 100_000_000_000
    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(time, "monotonic", lambda: now / 1e9)
    monkeypatch.setattr(time, "time", lambda: now / 1e9)
    monkeypatch.setenv("OASIS_STATION_DIR", str(tmp_path))
    monkeypatch.setattr(StationManager, "single_writer", property(lambda s: True))
    node: ConductorManagerNode = ConductorManagerNode()
    pad: StationInput = node._station_input
    motor: StationManager = node._station_manager
    pad.initialize()
    motor.enable_snapshots()
    owner: Experiment = Experiment(tmp_path, pad, motor)
    marker: Path = tmp_path / "estop"
    device: PeripheralInfo = PeripheralInfo()
    device.address, device.name, device.type = JOYSTICK_ADDRESS, "DualSense", 1

    def scan() -> None:
        msg: PeripheralScan = PeripheralScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.peripherals = [device]
        pad._on_peripheral_scan(msg)

    def report(key: str = "", age: int = 0) -> None:
        msg: PeripheralInput = _input_message(
            [_button("b", key == "b"), _button("a", key == "drive")],
            [
                _trigger("lefttrigger", 0),
                _trigger("righttrigger", float(key == "drive")),
            ],
        )
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now - age, 10**9)
        msg.name = device.name
        msg.controller_profile = "game.controller.default"
        pad._on_peripheral_input(msg)

    scan()
    for _ in range(8):
        now += 40_000_000
        report()
    assert pad.supervisor == device.address
    request: Row = REQUEST
    if case == "continuous":
        request = {
            **REQUEST,
            "continuous": True,
            "route": [0, 59, 0],
            "legs": [*REQUEST["legs"][:2], REQUEST["legs"][-1]],
        }
    data: bytes = json.dumps(request).encode()
    digest: str = hashlib.sha256(data).hexdigest()
    plan: Path = tmp_path / "plans" / (digest + ".json")
    plan.parent.mkdir()
    plan.write_bytes(data)
    plan.chmod(0o400)
    (tmp_path / "equipment.json").write_text(json.dumps(EQUIPMENT))
    (tmp_path / "17").mkdir()
    pending: Path = tmp_path / "operation.pending"
    reservation: str = json.dumps(
        {"session": 17, "recording": "operational", "digest": digest, "reserved_s": 180}
    )
    pending.write_text(reservation)

    def tick(msg: Row, rows: list[Row], **changes: object) -> Row:
        state: Row = {
            "observer": True,
            "camera_age": 0.14,
            "supervisor": pad.supervisor,
            "manual_owner": pad.manual_owner,
            "autonomous": pad.leased,
            "estop": pad.estop,
            "endpoint": True,
            "fault": "",
            "ff": [0, 0],
            "missed_batches": 0,
            "programmed": rows[0]["pwm"],
            "tap_v": rows[0]["tap_v"],
            "volts": rows[0]["v"],
            "duty": motor.motor_duty_cycle,
            "electrical_ready": True,
            "sources_ready": True,
            "camera_progress_ns": now,
            "view": {"ns": now - 140000000, "pipeline_valid": True},
        }
        state.update(changes)
        reply: Row = owner.tick(
            msg,
            state,
            {"rows": rows, "overflow": False},
            [],
            now / 1e9 - (0.101 if case == "stale_owner" and "withdraw" in msg else 0),
        )
        return {**state, **reply, **owner.result, "programmed": rows[0]["pwm"]}

    ready: Row = tick({"action": "preview", "digest": digest}, batch(now))
    command: Row = {
        "action": "run",
        "mode": "event",
        "session": 17,
        "digest": digest,
        "plan": ready["plan"],
        "supervisor": pad.supervisor,
        "clear": "fixture",
        "generation": ready["generation"],
        "recording": "operational",
        "pre_roll_s": 0,
    }
    drive: Operation = Operation(request)
    frames: list[int] = list(EXPOSURES)
    for i in range(55):
        now += 40_000_000
        if i % 20 == 0:
            scan()
        if not (
            case == "stale_pad"
            and drive.power_start
            and now - drive.power_start > 400000000
        ):
            report()
        rows: list[Row] = batch(now, int(motor.motor_duty_cycle * 1023))
        if not drive.power_start and i % 2 == 0:
            rows.append({"kind": "station", "ns": now - 140000000, "rear_m": ORIGIN})
        elif (
            drive.power_start
            and frames
            and drive.power_start + frames[0] <= now - 120000000
        ):
            stamp: int = frames.pop(0)
            rows.append(
                {
                    "kind": "station",
                    "ns": drive.power_start + stamp,
                    "rear_m": ORIGIN if stamp == EXPOSURES[0] else REAR,
                }
            )
        if case == "continuous" and drive.power_start and rows[-1]["kind"] == "station":
            rows[-1]["rear_m"] -= (len(EXPOSURES) - len(frames)) * 0.006
        if case in ("lost_attendance", "b_waiting") and drive.power_start:
            # A fresh client request and a fresh pad cannot renew a lost console
            command.update(sent=now / 1e9, attendance=owner.attendance)
            if case == "b_waiting":
                report("b")
                assert pad.estop and not pad.leased and not motor.motor_duty_cycle
        else:
            command.update(sent=now / 1e9, attendance=now / 1e9)
        if case == "clock_jump" and drive.power_start:
            monkeypatch.setattr(time, "time", lambda: now / 1e9 + 1)
        if case in ("renew_failure", "failure_renew") and drive.power_start:
            from oasis_control.nodes.station_service import select_command

            # The foreground wait can fail with its renewal already queued
            failed: Row = {"action": "stop", "failed": True, "session": 17}
            requests: list[Row] = [command, failed]
            if case == "failure_renew":
                requests.reverse()
            response: Row = tick(select_command(requests, True, owner.session), rows)
            assert not pad.leased and not motor.motor_duty_cycle
            assert pad.estop and marker.exists()
            assert response["protected"]
            assert response["reason"] == "capture client failure"
            owner.close()
            return
        if "withdraw" in command:
            break
        state: Row = tick(command, rows)
        if pad.estop:
            if case == "clock_jump":
                assert state["reason"] == "Clock discontinuity"
            elif case == "lost_attendance":
                assert state["reason"] == "Attendance expired"
                assert now - drive.power_start == 200_000_000
            else:
                assert case in ("stale_pad", "b_waiting")
            assert not motor.motor_duty_cycle and not pad.leased
            owner.close()
            return
        if case == "continuous" and drive.index == 2:
            for j in range(270):
                now += 40000000
                if j % 20 == 0:
                    # This test advances 11 virtual seconds in a few ms.
                    # Give the real journal thread a turn between scans.
                    time.sleep(0.001)
                    scan()
                report()
                state = tick(
                    {
                        "action": "renew",
                        "session": 17,
                        "index": 1,
                        "attendance": now / 1e9,
                        "sent": now / 1e9,
                    },
                    batch(now, 59),
                )
                assert pad.leased and not pad.estop
            owner.close()
            return
        decision: Row = drive.step(state, now)
        command = {**decision, "action": "renew", "session": 17, "decision_ns": now}
    assert drive.terminal and command["index"] == 1 and motor.motor_duty_cycle > 0
    if case == "b_first":
        report("b")
    if case == "existing":
        pad.protect()
    if case == "untyped":
        command.pop("failure_kind", None)
    if case == "wrong_code":
        command["failure_kind"] = "unknown"
    if case == "wrong_index":
        command["index"] = 2
    if case == "unverified":
        rows[0]["firmware_reported"] = False
    if case == "late":
        command["sent"] -= 0.1
    if case == "decision_late":
        command["decision_ns"] -= 250000000
    if case == "new_motion":
        rows.append({"kind": "station", "ns": now - 80000000, "rear_m": 0.09})
    if case == "fault":
        motor.branch_checks.append((0, (3.0, 0.22, 0.0, True)))
    if case in ("publish_failed", "runtime_failed"):

        def fail(*args: object, **kwargs: object) -> None:
            if case == "runtime_failed":
                raise RuntimeError("zero failed")
            raise OSError("zero failed")

        with monkeypatch.context() as errors:
            errors.setattr(motor, "set_motor_pwm", fail)
            if case == "publish_failed":
                with pytest.raises(OSError):
                    tick(command, rows)
            else:
                tick(command, rows)
                assert (
                    owner.result["protected"] and owner.result["phase"] == "withdrawal"
                )
        assert pad.estop and marker.exists() and not pad.leased
        owner.close()
        return
    tick(json.loads(json.dumps(command)), rows)
    assert not pad.leased and not owner.active and not motor.motor_duty_cycle
    if case in (
        "b_first",
        "existing",
        "untyped",
        "late",
        "decision_late",
        "fault",
        "new_motion",
        "wrong_code",
        "wrong_index",
        "stale_owner",
        "unverified",
    ):
        assert pad.estop and marker.exists() and owner.result["protected"]
        owner.close()
        return
    assert not pad.estop and not marker.exists()
    assert owner.result["phase"] == "withdrawal" and not owner.result["protected"]
    assert owner.result["failure_kind"] == "departure_no_motion"
    for i in range(1, 27):
        now += 40_000_000
        if i == 10:
            scan()
        if case == "b_queued" and i == 1:
            report("b", 40000000)
        elif case == "stale_b" and i == 12:
            report("b", 300000000)
        elif case == "b_tail" and i == 12:
            report("b")
        elif case != "tail_pad_loss":
            report("drive" if case == "nonneutral" and i > 2 else "")
        assert not pad.manual_owner and not motor.motor_duty_cycle
        rows = batch(now)
        msg: Row = {
            "action": "status",
            "session": 17,
            "attendance": now / 1e9,
            "sent": now / 1e9,
        }
        if case == "tail_pulse_loss":
            msg = {}
        if case == "stop_client" and i == 3:
            msg.update(action="stop", failed=True)
        if case == "no_timer":
            rows = batch(now, 59)
        if case == "one_tap":
            rows[0]["tap_v"] = [0]
        if case == "hot_taps":
            rows[0]["tap_v"] = [1, 1]
        if case == "missing_meter":
            rows = rows[:1]
        if case == "tail_adc_gap" and i == 2:
            rows[0]["firmware_reported"] = False
        if i % 2:
            view: Row = {"kind": "station", "ns": now - 140000000, "rear_m": REAR}
            if case == "tail_motion" and i == 3:
                view["rear_m"] = REAR + 0.02
            if case == "tail_missing_rear" and i == 5:
                view.pop("rear_m")
            rows.append(view)
        bad: bool = case == "end_nonzero" and i >= 25
        tick(
            msg,
            rows,
            programmed=59 if bad else rows[0]["pwm"],
            fault="FF1" if case == "tail_fault" and i == 2 else "",
        )
        if not owner.trace:
            break
    assert owner.result["phase"] == "idle" and not owner.trace
    assert (
        pending.read_text() == reservation
        and not (tmp_path / "17" / "park.json").exists()
    )
    final: Row = json.loads(
        (tmp_path / "17" / "owner.jsonl").read_text().splitlines()[-1]
    )["result"]
    assert (
        final["reason"] != "completed"
        and final["failure_kind"] == "departure_no_motion"
    )
    if case not in ("still", "nonneutral"):
        assert marker.exists() and pad.estop and final["protected"]
        return
    assert not marker.exists() and not pad.estop and not final["protected"]
    assert final["zero_ns"] > final["stop_ns"]
    for key, age in [("", 500000000), ("", 40000000), ("drive", 0), ("drive", 0)]:
        now += 20000000
        report(key, age)
        assert not pad.manual_owner and not motor.motor_duty_cycle
    now += 20000000
    report()
    assert not pad.manual_owner and not motor.motor_duty_cycle
    now += 20000000
    # A manual handoff also needs a fresh independent pin readback
    assert motor.join
    motor.join.last = now
    motor.join.latest = Rail(
        None, 0.0, programmed=0, snapshot=batch(now)[0]["snapshot"]
    )
    report("drive")
    assert pad.manual_owner == device.address and motor.motor_duty_cycle > 0
    now += 20000000
    report("b")
    assert pad.estop and marker.exists() and not motor.motor_duty_cycle
