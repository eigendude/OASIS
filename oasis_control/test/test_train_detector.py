################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise independent rules with plain samples and an explicit clock."""

from __future__ import annotations

from typing import Any

import pytest

from oasis_control.train import topics
from oasis_control.train.incidents import MS
from oasis_control.train.incidents import Incident
from oasis_control.train.incidents import Thresholds
from oasis_control.train.record import Record
from oasis_control.train.supervision import TrainDetector


START: int = 1000 * MS
STATION, FAR = topics.METERS


def _record(topic: str, ms: int, **data: Any) -> Record:
    ns: int = START + ms * MS
    sec, nanos = divmod(ns, 10**9)
    msg: dict[str, Any] = {"header": {"stamp": {"sec": sec, "nanosec": nanos}}}
    if topic in topics.METERS:
        msg.update(current=0.2, voltage=4.0, power=0.0, overcurrent=False, status=0)
    elif topic == topics.CONDUCTOR:
        msg.update(motor_voltage=4.0, motor_ff1_count=0, motor_ff2_count=0)
    elif topic == topics.TRACTION:
        msg.update(
            input_address="",
            mode="free",
            estop=False,
            awaiting_neutral=False,
            requested_command=0.4,
            duty_cycle=0.35,
            target_voltage=4.0,
        )
    elif topic == topics.INPUT:
        msg.update(
            address="pad",
            digital_buttons=[{"name": "a", "pressed": 1}],
            analog_buttons=[{"name": "righttrigger", "magnitude": 0.4}],
        )
    msg.update(data)
    return Record(topic, ns + 2 * MS, msg)


def _cycle(
    det: TrainDetector,
    ms: int,
    target: float = 4,
    rail: float = 4,
    station: float = 0.2,
    far: float = 0.2,
    **kw: Any,
) -> list[Incident]:
    updates: list[Incident] = []
    for sample in (
        _record(topics.TRACTION, ms, target_voltage=target, **kw),
        _record(topics.CONDUCTOR, ms, motor_voltage=rail),
        _record(FAR, ms, current=far),
        _record(STATION, ms, current=station),
    ):
        updates.extend(det.update(sample))
    return updates


def test_motion_context_and_interlocks() -> None:
    d: TrainDetector = TrainDetector(START)
    for ms, target, rail, phase in [
        (0, 0, 0, "stationary"),
        (100, 4, 0, "accelerating"),
        (200, 4, 3, "accelerating"),
        (300, 0, 4, "braking"),
        (400, -3, 1, "reversing"),
        (500, -3, -1, "reversing"),
        (600, -3, -3, "reversing"),
        (700, -3, -3, "reversing"),
        (800, -3, -3, "reverse"),
    ]:
        assert not _cycle(d, ms, target, rail, mode="kid")
        assert d.state.phase == phase
    for ms in range(900, 1600, 100):
        assert not _cycle(d, ms, station=0.1, far=0.04, mode="hold", estop=True)
        assert d.state.phase == "inhibited"
    assert not _cycle(d, 1600, mode="park", awaiting_neutral=True)
    assert d.state.mode == "park"


def test_contact_requires_independent_contiguous_pairs() -> None:
    d: TrainDetector = TrainDetector(START)
    for t in (0, 100, 300, 400):
        assert not _cycle(d, t, station=0.11, far=0.05)
    (event,) = _cycle(d, 500, station=0.11, far=0.05)
    assert event.kind == "contact_loss"
    assert event.onset_ns == START + 300 * MS
    assert event.detected_ns == START + 502 * MS
    assert not _cycle(d, 600, -4, -3, 0.11, 0.05)
    (close,) = _cycle(d, 700, -4, -4)
    assert (
        close.resolution == "load_returned" and close.detected_ns == event.detected_ns
    )
    for t in range(800, 1200, 100):
        assert not _cycle(d, t, 0, 2, 0.11, 0.05)


def test_no_pairing_by_receipt_or_across_bad_samples() -> None:
    d: TrainDetector = TrainDetector(START)
    for t in range(0, 600, 100):
        d.update(_record(STATION, t))
        d.update(_record(FAR, t + 1))
    assert d.pairs == 0 and ("unpaired_meters", "feeders") in d.state.active
    d.update(_record(STATION, 600))
    d.update(_record(FAR, 600))
    assert d.pairs == 1
    for t in (700, 800):
        assert not _cycle(d, t, station=0.1, far=0.04)
    (event,) = d.update(_record(FAR, 900, current="nan"))
    assert event.kind == "invalid_telemetry"
    assert not any(
        e.kind == "contact_loss" for e in _cycle(d, 1000, station=0.1, far=0.04)
    )
    assert d.update(_record(FAR, 1000))[0].kind == "invalid_telemetry"


def test_share_needs_abrupt_change_under_stable_drive() -> None:
    d: TrainDetector = TrainDetector(START)
    for t in range(0, 600, 100):
        assert not _cycle(d, t, station=0.12, far=0.25)
    (shift,) = _cycle(d, 600, station=0.22, far=0.1)
    assert shift.kind == "share_shift" and shift.severity == "review"
    assert _cycle(d, 700, target=6, station=0.12, far=0.25)[0].closed_ns
    assert not _cycle(d, 800, target=6, station=0.12, far=0.25)


def test_rail_loss_waits_for_settling_and_independent_samples() -> None:
    d: TrainDetector = TrainDetector(START)
    for t in range(0, 500, 100):
        assert not _cycle(d, t, rail=0, station=0.1, far=0.03)
    (event,) = _cycle(d, 500, rail=0, station=0.1, far=0.03)
    assert event.kind == "voltage_loss" and event.onset_ns == START + 400 * MS
    assert _cycle(d, 600)[0].resolution == "recovered"


def test_single_meter_high_hardware_flags_and_fault_counter() -> None:
    d: TrainDetector = TrainDetector(START, Thresholds(high_samples=2))
    assert not d.update(_record(FAR, 0, current=0.4))
    assert d.update(_record(FAR, 100, current=0.4))[0].kind == "high_current"
    changes: list[Incident] = d.update(_record(FAR, 200, status=2, overcurrent=True))
    assert {e.kind for e in changes if not e.closed_ns} == {
        "overcurrent",
        "invalid_telemetry",
    }
    assert changes[0].severity == "critical"
    assert not d.update(_record(topics.CONDUCTOR, 200, motor_ff1_count=3))
    (fault,) = d.update(_record(topics.CONDUCTOR, 300, motor_ff1_count=4))
    assert fault.kind == "driver_fault" and fault.evidence["increase"] == 1
    assert (
        d.update(_record(topics.CONDUCTOR, 400, motor_ff1_count=4))[0].resolution
        == "counter_stable"
    )
    assert any(
        e.kind == "counter_reset" for e in d.update(_record(topics.CONDUCTOR, 500))
    )


def test_silent_deadlines_and_clock_discontinuity() -> None:
    d: TrainDetector = TrainDetector(START, Thresholds(discovery_ms=10))
    d.update(_record(topics.INPUT, 0))
    assert not any(e.kind == "controller_gap" for e in d.advance(START + 249 * MS))
    assert d.advance(START + 250 * MS)[0].kind == "controller_gap"
    assert ("telemetry_gap", STATION) in d.state.active
    with pytest.raises(ValueError):
        d.advance(START)


def test_decisions_in_both_orders_missing_vs_rejected() -> None:
    d: TrainDetector = TrainDetector(START, Thresholds(rejected_reports=2))
    for t in (0, 50, 100):
        inputs: Record = _record(topics.INPUT, t)
        decision: Record = _record(
            topics.TRACTION,
            t,
            input_address="pad",
            input_stamp_ns=START + t * MS,
            input_accepted=t == 100,
        )
        for r in ((inputs, decision) if t == 0 else (decision, inputs)):
            d.update(r)
        assert (("command_rejected", "pad") in d.state.active) == (t == 50)
    for t in (150, 200):
        d.update(_record(topics.INPUT, t))
        d.update(
            _record(
                topics.TRACTION,
                t,
                input_address="other",
                input_stamp_ns=START + t * MS,
                input_accepted=True,
            )
        )
    assert any(e.kind == "decision_missing" for e in d.advance(START + 510 * MS))
    assert ("command_rejected", "pad") not in d.state.active


def test_threshold_validation() -> None:
    with pytest.raises(ValueError):
        Thresholds(contact_pairs=0)
    with pytest.raises(ValueError):
        Thresholds(share_step=1.1)
    with pytest.raises(ValueError):
        Thresholds(far_idle_a=float("nan"))


def test_clipped_supply_and_missing_rail_adc_are_distinct() -> None:
    d: TrainDetector = TrainDetector(START)
    pins: list[dict[str, float]] = [
        {"analog_pin": 0, "analog_value": 1.0},
        {"analog_pin": 3, "analog_value": 0.0},
        {"analog_pin": 4, "analog_value": 0.2},
    ]
    assert not d.update(_record(topics.ADC, 0, readings=pins))
    assert d.saturated == 1
    assert not _cycle(d, 0, station=0.1, far=0.04)
    assert not _cycle(d, 100, station=0.1, far=0.04)
    assert (
        d.update(_record(topics.ADC, 200, readings=pins[:-1]))[0].kind
        == "invalid_telemetry"
    )
    for t in range(200, 800, 100):
        assert not any(
            e.kind in ("contact_loss", "voltage_loss")
            for e in _cycle(d, t, rail=0, station=0.1, far=0.04)
        )
    assert ("telemetry_gap", topics.ADC) in d.state.active


def test_sequence_break_interrupts_pair_persistence() -> None:
    d: TrainDetector = TrainDetector(START)
    for t in (0, 100):
        d.update(_record(topics.TRACTION, t))
        d.update(_record(topics.CONDUCTOR, t))
        sample: Record = _record(FAR, t, current=0.05)
        d.update(Record(FAR, sample.received_ns, sample.message, sequence=t // 100 + 1))
        d.update(_record(STATION, t, current=0.11))
    d.update(_record(topics.TRACTION, 200))
    d.update(_record(topics.CONDUCTOR, 200))
    sample = _record(FAR, 200, current=0.05)
    (event,) = d.update(Record(FAR, sample.received_ns, sample.message, sequence=4))
    assert event.kind == "stream_break"
    assert d.update(_record(STATION, 200, current=0.11)) == []
