################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay deterministic clocks and native-shaped reports through both roles."""
from __future__ import annotations

from typing import Any

import pytest

from oasis_control.traction.control import Operation as Op
from oasis_control.train import topics as t
from oasis_control.train.clear import MOVE_NS
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import TARGET
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.record import Record


DRIVER: str = "ab" * 16
SUPERVISOR: str = "cd" * 16
# Simulate a complete scan every 85 ms
STEP: int = 85_000_000


class Trial:

    def __init__(self, supervisor: bool) -> None:
        self.now: int = 10**10
        self.role: Clearance = Clearance(supervisor, DRIVER, SUPERVISOR, self.now)
        self.status: dict[str, Any] = {
            "epoch": "boot",
            "session": "",
            "owner": "none",
            "owner_id": "",
            "mode": "free",
            "phase": "idle",
            "permitted": True,
            "writer_gid": SUPERVISOR,
            "operation": Op.PERMIT,
            "accepted": True,
            "enabled": True,
            "estop": False,
            "driver_fault": False,
            "feedback_fresh": True,
            "awaiting_neutral": False,
            "duty_cycle": 0.0,
            "measured_voltage": 0.0,
            "requested_voltage": 0.0,
            "limited_voltage": 0.0,
            "ramped_voltage": 0.0,
            "placement_stable": True,
            "operator_address": "pad",
        }
        self.buttons: dict[str, bool] = dict.fromkeys(
            ("a", "b", "x", "y", "back", "start"), False
        )
        self.data: dict[str, dict[str, Any]] = {
            t.STATUS: self.status,
            t.CHECKERBOARD: {"data": False},
            t.INPUT: {
                "address": "pad",
                "analog_sticks": [{"y": 0.0}] * 2,
                "analog_buttons": [
                    {"name": k, "magnitude": 0.0}
                    for k in ("lefttrigger", "righttrigger")
                ],
            },
            t.ADC: {
                "readings": [
                    {
                        "analog_pin": k,
                        "analog_value": 1.0 if k == 0 else 0.0,
                        "reference_voltage": 5.0,
                    }
                    for k in (0, 3, 4)
                ]
            },
            t.CONDUCTOR: {
                "motor_ff1_count": 0,
                "motor_ff2_count": 0,
                "motor_voltage": 0.0,
                "duty_cycle": 0.0,
            },
            **{
                k: {
                    "power": -0.02,
                    "current": 0.04,
                    "voltage": 9.0,
                    "overcurrent": False,
                    "status": 0,
                }
                for k in t.METERS
            },
        }

    def frame(self, omit: str = "") -> list[Request]:
        self.now += STEP
        self.data[t.INPUT]["digital_buttons"] = [
            {"name": k, "pressed": v} for k, v in self.buttons.items()
        ]
        self.status["command_stamp_ns"] = self.now - 1
        for topic in REQUIRED:
            if topic == omit:
                continue
            data: dict[str, Any] = self.data[topic]
            sec, nano = divmod(self.now, 10**9)
            data["header"] = {"stamp": {"sec": sec, "nanosec": nano}}
            self.role.observe(
                Record(topic, self.now, dict(data), self.now, publisher="publisher"),
                self.now,
            )
        return self.role.tick(self.now)

    def place(self) -> None:
        assert self.frame() == [
            Request(Op.PERMIT if self.role.supervising else Op.ACQUIRE, "boot")
        ]
        self.status.update(session="token", phase="positioning")
        for _ in range(36):
            assert all((r.voltage == 0 for r in self.frame()))
        self.status.update(phase="ready", owner="reserved", owner_id=DRIVER)
        assert all((r.voltage == 0 for r in self.frame()))

    def move(self) -> None:
        self.place()
        self.buttons["a"] = True
        self.status.update(phase="pressed")
        assert all((r.voltage == 0 for r in self.frame()))
        self.buttons["a"] = False
        self.status.update(phase="confirmed")
        assert all((r.voltage == 0 for r in self.frame()))
        assert self.frame() == (
            [Request(Op.PERMIT, "boot")]
            if self.role.supervising
            else [
                Request(Op.HEARTBEAT, "token"),
                Request(Op.SET_VOLTAGE, "token", TARGET),
            ]
        )
        self.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=TARGET,
            limited_voltage=TARGET,
            ramped_voltage=0.05,
            duty_cycle=0.05 * 0.020527,
        )
        assert self.frame()
        assert self.role.running


def test_r60_renew_before_driver_dispatch_gap() -> None:
    driver = Trial(False)
    driver.move()
    assert not driver.role.tick(driver.now + 24_000_000)
    request = [Request(Op.HEARTBEAT, "token"), Request(Op.SET_VOLTAGE, "token", TARGET)]
    assert driver.role.tick(driver.now + 76_000_000) == request
    assert driver.role.tick(driver.now + 216_000_000) == request
    assert driver.role.tick(driver.now + 251_000_000) == [Request(Op.CANCEL, "token")]


def test_permit_during_last_healthy_poll_before_scheduler_gap() -> None:
    # L81 lost 162 ms of decision time and the next ack took 41 ms.
    # L80 had a healthy poll 57 ms after its final accepted renewal.
    supervisor = Trial(True)
    driver = Trial(False)
    for trial in (driver, supervisor):
        trial.move()
        assert not trial.role.tick(trial.now + 49_000_000)
    assert supervisor.role.tick(supervisor.now + 57_000_000) == [
        Request(Op.PERMIT, "boot")
    ]
    assert not driver.role.tick(driver.now + 57_000_000)
    # Renewal cannot carry stale observations past their original deadlines.
    assert supervisor.role.tick(supervisor.now + 251_000_000) == [
        Request(Op.WITHDRAW, "boot")
    ]


@pytest.mark.parametrize("supervisor", [True, False])
def test_stop_first_visible_and_no_retry(supervisor: bool) -> None:
    trial: Trial = Trial(supervisor)
    trial.move()
    trial.data[t.CHECKERBOARD]["data"] = True
    assert trial.frame() == [
        Request(Op.WITHDRAW, "boot") if supervisor else Request(Op.RELEASE, "token")
    ]
    assert trial.role.reason == "checkerboard_clear"
    assert not trial.frame()


@pytest.mark.parametrize("topic", REQUIRED)
def test_independent_expiry(topic: str) -> None:
    trial: Trial = Trial(True)
    trial.move()
    for _ in range(3):
        decision: list[Request] = trial.frame(topic)
    assert decision == [Request(Op.WITHDRAW, "boot")]
    assert "stale" in trial.role.reason or "unpaired" in trial.role.reason


@pytest.mark.parametrize(
    "topic,bad",
    [
        (t.METERS[0], {"current": float("nan")}),
        (t.METERS[1], {"overcurrent": True}),
        (t.STATUS, {"driver_fault": True}),
        (t.STATUS, {"estop": True}),
        (t.STATUS, {"measured_voltage": 3.2}),
        (t.STATUS, {"limited_voltage": -1.0}),
        (t.STATUS, {"owner_id": "other"}),
        (t.STATUS, {"ramped_voltage": 2.2}),
        (t.CONDUCTOR, {"motor_ff1_count": 1}),
        (t.ADC, {"readings": []}),
    ],
)
def test_invalid_telemetry(topic: str, bad: dict[str, Any]) -> None:
    trial: Trial = Trial(True)
    trial.move()
    trial.data[topic].update(bad)
    assert trial.frame() == [Request(Op.WITHDRAW, "boot")]


def test_timeout_no_escalation() -> None:
    trial: Trial = Trial(False)
    trial.move()
    while trial.now + STEP < trial.role.start + MOVE_NS:
        assert trial.frame()[-1].voltage == TARGET
    assert trial.frame() == [Request(Op.CANCEL, "token")]
    assert trial.role.reason == "movement_timeout"
    assert not trial.frame()


def test_no_independent_press_or_permit() -> None:
    trial: Trial = Trial(True)
    trial.place()
    trial.status.update(phase="confirmed")
    for _ in range(3):
        assert not trial.frame()
    assert not trial.role.start


def test_held_button_does_not_confirm() -> None:
    trial: Trial = Trial(False)
    trial.buttons["a"] = True
    trial.place()
    assert not trial.role.start
    assert trial.role.reason == "missing_ready_evidence"


def test_takeover() -> None:
    trial: Trial = Trial(False)
    trial.move()
    trial.buttons["x"] = True
    assert trial.frame() == [Request(Op.CANCEL, "token")]
    assert trial.role.reason == "manual_takeover"


@pytest.mark.parametrize("meter", (*t.METERS, t.CONDUCTOR, t.ADC))
@pytest.mark.parametrize(
    "receipt,dispatch,expected",
    [
        (225, 252, ""),
        (249, 252, ""),
        (250, 252, "gap:"),
        (None, 252, "gap:"),
        (149, 252, "gap:"),
        (253, 252, "gap:"),
        (225, 385, "invalid_time_or_source:"),
    ],
)
def test_local_feedback_delivery_boundary(
    meter: str, receipt: int | None, dispatch: int, expected: str
) -> None:
    trial = Trial(True)
    trial.move()
    evidence = trial.role.inputs
    base = trial.now
    ms = 1_000_000
    data = dict(trial.data[meter])
    # A 135 ms scan interval, followed by DDS delivery and queued dispatch.
    sec, nano = divmod(base + 135 * ms, 10**9)
    data["header"] = {"stamp": {"sec": sec, "nanosec": nano}}
    scan = Record(
        meter,
        base + dispatch * ms,
        data,
        base + 150 * ms,
        None if receipt is None else base + receipt * ms,
        publisher="publisher",
    )
    reason = evidence.observe(scan, base + dispatch * ms)
    if expected:
        assert reason == expected + meter
        assert evidence.deadlines[meter] == base + 250 * ms
    else:
        assert not reason
        assert evidence.deadlines[meter] == base + 385 * ms
        # A queued local report cannot extend the paired scan deadline.
        assert evidence.paired_until <= base + 250 * ms


def test_meter_queue_does_not_reopen_an_expired_session() -> None:
    trial = Trial(True)
    trial.move()
    trial.now += 250_000_000
    assert trial.role.tick(trial.now) == [Request(Op.WITHDRAW, "boot")]
    trial.frame()
    assert trial.role.reason.startswith("stale:")
    assert trial.role.stopped


@pytest.mark.parametrize("supervisor", [True, False])
def test_l54_adc_dispatch(supervisor: bool) -> None:
    trial = Trial(supervisor)
    trial.move()
    evidence = trial.role.inputs
    base = trial.now
    data = dict(trial.data[t.ADC])
    # Sequence 643643 relative to the preceding physical ADC sample.
    sec, nano = divmod(base + 106_872_000, 10**9)
    data["header"] = {"stamp": {"sec": sec, "nanosec": nano}}
    scan = Record(
        t.ADC,
        base + 274_893_722,
        data,
        base + 107_738_139,
        base + 108_186_638,
        publisher="publisher",
    )
    assert not evidence.observe(scan, base + 274_893_722)
    assert evidence.deadlines[t.ADC] == base + 356_872_000
    assert evidence.paired_until <= base + 250_000_000


@pytest.mark.parametrize("supervisor", [True, False])
def test_r61_discovery_tail_never_renews(supervisor: bool) -> None:
    trial = Trial(supervisor)
    now = trial.now + 127_000_000
    topic = t.METERS[1]
    data = trial.data[topic].copy()
    sec, nsec = divmod(now - 268_000_000, 10**9)
    data["header"] = {"stamp": {"sec": sec, "nanosec": nsec}}
    sample = Record(
        topic,
        now,
        data,
        now - 259_000_000,
        publisher="publisher",
        dds_received_ns=now - 254_000_000,
    )
    trial.role.observe(sample, now)
    assert not trial.role.reason
    assert topic not in trial.role.inputs.deadlines
    assert not trial.role.inputs.paired_until
    assert not trial.role.tick(now)
    trial.now = now
    assert trial.frame()
    trial.role.observe(sample, now + STEP)
    assert trial.role.reason
    data["overcurrent"] = True
    fault = Trial(supervisor)
    fault.role.observe(sample, now)
    assert fault.role.reason


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("leading", [0, 1])
def test_l88_burst_pairs_original_scan(supervisor: bool, leading: int) -> None:
    trial = Trial(supervisor)
    evidence = trial.role.inputs
    zero = trial.now + 500_000_000
    # Microseconds relative to the L88 decision. The last counterpart
    # was in DDS, but only processed after cancellation.
    for side, age, lag in [
        (leading, 282500, 74100),
        (leading, 182600, 72500),
        (leading, 84800, 70800),
        (1 - leading, 282500, 62900),
        (1 - leading, 182600, 17600),
    ]:
        key = t.METERS[side]
        stamp = zero - age * 1000
        now = zero - lag * 1000
        data = trial.data[key].copy()
        sec, ns = divmod(stamp, 10**9)
        data["header"] = {"stamp": {"sec": sec, "nanosec": ns}}
        assert not evidence.observe(
            Record(key, now, data, stamp + 1000, stamp + 2000, publisher="publisher"),
            now,
        )
        if age == 282500:
            assert evidence.paired_until < zero
    assert evidence.paired_until == zero + 67_400_000
