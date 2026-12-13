################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Manual positioning, timed admission and single-use operator confirmation."""

from __future__ import annotations

from dataclasses import replace
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _trigger
from test.test_traction_control import Rig

import pytest

from oasis_control.traction.control import Operation as Op
from oasis_control.train.initialization import CONFIRM_NS
from oasis_control.train.initialization import Initialization
from oasis_control.train.placement import Placement


def _ready(rig: Rig) -> None:
    rig.reserve()
    rig.condition = rig.ns
    rig.pad()
    rig.control.tick(rig.sample())
    rig.control.tick(rig.sample(2))
    assert rig.control.owner == "reserved"
    assert rig.policy.phase == "ready" and not rig.motor.pwm


def test_default_dwell_is_continuous_and_measured() -> None:
    rig: Rig = Rig()
    rig.policy = Initialization()
    rig.control.gate = rig.policy
    rig.reserve()
    rig.condition = rig.ns
    for step in range(45):
        rig.pad()
        rig.control.tick(rig.sample(100))
        assert rig.send(Op.PERMIT)
        assert rig.send(Op.HEARTBEAT)
        if step == 10:
            rig.policy.feedback(0.11)
        if step == 23:
            rig.condition += 1
        if step < 44:
            assert not rig.control.exclusive
    assert rig.control.exclusive and not rig.motor.pwm
    assert (
        rig.policy.events[-1].stamp_ns - rig.policy.events[0].stamp_ns >= 4_500_000_000
    )


@pytest.mark.parametrize("volts", [0.101, -0.101, float("nan")])
def test_rail_must_be_settled(volts: float) -> None:
    rig: Rig = Rig()
    rig.reserve()
    rig.voltage = volts
    rig.condition = rig.ns
    rig.pad()
    for _ in range(4):
        rig.control.tick(rig.sample(10))
    assert not rig.control.exclusive


def test_held_a_during_positioning_never_confirms() -> None:
    rig: Rig = Rig()
    rig.reserve()
    rig.condition = rig.ns
    rig.station._on_peripheral_input(_input_message())
    rig.station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 0.4)])
    )
    assert rig.control.owner == "manual" and rig.motor.pwm > 0
    rig.control.tick(rig.sample(5))
    rig.station._on_peripheral_input(_input_message([_button("a")]))
    assert not rig.motor.pwm
    for _ in range(4):
        rig.control.tick(rig.sample(5))
    assert rig.policy.phase == "positioning"
    rig.station._on_peripheral_input(_input_message())
    rig.control.tick(rig.sample())
    rig.control.tick(rig.sample(2))
    assert rig.policy.phase == "ready"
    rig.station._on_peripheral_input(_input_message([_button("a")]))
    rig.station._on_peripheral_input(_input_message([_button("a")]))
    assert rig.policy.phase == "pressed" and not rig.motor.pwm
    rig.station._on_peripheral_input(_input_message())
    assert rig.policy.phase == "confirmed" and not rig.motor.pwm


@pytest.mark.parametrize(
    "key", ["righttrigger", "lefttrigger", "x", "back", "start", "y"]
)
def test_ready_motion_returns_to_positioning_through_neutral(key: str) -> None:
    rig: Rig = Rig()
    _ready(rig)
    if key.endswith("trigger"):
        rig.station._on_peripheral_input(
            _input_message([_button("a")], [_trigger(key, 1.0)])
        )
    else:
        rig.station._on_peripheral_input(_input_message([_button(key)]))
    assert rig.policy.phase == "positioning" and not rig.control.exclusive
    assert rig.station.awaiting_neutral and rig.station.mode == "free"
    rig.station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 0.5)])
    )
    assert not rig.motor.pwm
    rig.station._on_peripheral_input(_input_message())
    rig.station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 0.5)])
    )
    assert rig.motor.pwm > 0 and rig.control.owner == "manual"


@pytest.mark.parametrize("loss", ["visible", "feedback", "voltage", "operator"])
def test_revalidate_between_acceptance_and_first_output(loss: str) -> None:
    rig: Rig = Rig()
    _ready(rig)
    rig.pad(a=True)
    rig.pad()
    assert rig.send(Op.SET_VOLTAGE, 1)
    if loss == "visible":
        rig.condition = 0
    if loss == "voltage":
        rig.policy.feedback(0.2)
    if loss == "operator":
        rig.sample(150)
        assert rig.send(Op.PERMIT)
        assert rig.send(Op.HEARTBEAT)
        assert rig.send(Op.SET_VOLTAGE, 1)
    state = rig.sample(110)
    if loss == "feedback":
        state = replace(state, unavailable="feedback_stale")
    rig.control.tick(state)
    assert not rig.motor.pwm and not rig.control.exclusive
    assert rig.policy.phase in ("positioning", "idle")
    assert rig.station.awaiting_neutral


def test_unconfirmed_and_queued_voltage_cannot_start() -> None:
    rig: Rig = Rig()
    _ready(rig)
    rig.pad(a=True)
    assert not rig.send(Op.SET_VOLTAGE, 1)
    rig.stopped("confirmation_required")
    _ready(rig)
    rig.pad(a=True)
    rig.sample(10)
    rig.pad()
    assert not rig.send(Op.SET_VOLTAGE, 1, age=5_000_000)
    rig.stopped("before_confirmation")


def test_event_order_and_stop_without_reacquisition() -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.condition = 0
    rig.control.tick(rig.sample(10))
    assert rig.control.owner == "autonomous"
    rig.pad(clear=False)
    rig.stopped("manual_takeover")
    rig.pad()
    rig.control.tick(rig.sample(10))
    assert not rig.control.session and not rig.motor.pwm
    assert [event.phase for event in rig.policy.events] == [
        "positioning",
        "ready",
        "pressed",
        "confirmed",
        "running",
        "idle",
    ]
    assert rig.policy.events[-1].reason == "manual_takeover"
    assert all(
        a.monotonic_ns < b.monotonic_ns and a.stamp_ns < b.stamp_ns
        for a, b in zip(rig.policy.events, rig.policy.events[1:])
    )


def test_visibility_requires_contiguous_fresh_frames() -> None:
    placement: Placement = Placement()
    for i in range(3):
        now: int = (i + 1) * 50_000_000
        placement.observe(False, now, b"camera", now, now)
        assert bool(placement.evidence(now)) == (i == 2)
    assert not placement.evidence(400_000_000)
    placement.observe(False, 150_000_000, b"camera", 410_000_000, 410_000_000)
    assert not placement.evidence(410_000_000)
    assert placement.faults
    placement.observe(True, 420_000_000, b"camera", 420_000_000, 420_000_000)
    assert not placement.evidence(420_000_000)


def test_timeout_and_b_during_confirmation() -> None:
    rig: Rig = Rig()
    _ready(rig)
    for _ in range(CONFIRM_NS // 100_000_000):
        rig.pad()
        rig.control.tick(rig.sample(100))
        if not rig.control.session:
            break
        assert rig.send(Op.PERMIT) and rig.send(Op.HEARTBEAT)
    rig.stopped("confirmation_timeout")
    _ready(rig)
    rig.station._on_peripheral_input(_input_message([_button("b")]))
    assert rig.station.estop
    rig.stopped("estop")


def test_positioning_failure_supersedes_old_manual_stop() -> None:
    rig: Rig = Rig()
    rig.control.stop_reason = "controller_timeout"
    rig.reserve()
    signal: Placement = Placement()
    signal.observe(True, rig.ns + 1, b"camera", rig.ns, rig.ns)
    assert signal.last_fault == "placement_future"
    rig.control.tick(
        replace(
            rig.sample(), signal_faults=signal.faults, signal_reason=signal.last_fault
        )
    )
    assert not rig.control.permitted and not rig.control.session
    assert rig.control.stop_reason == rig.policy.events[-1].reason == "placement_future"
    assert not rig.motor.pwm


def test_pending_supervisor_expiry_retains_cause_after_late_heartbeat() -> None:
    rig: Rig = Rig()
    rig.reserve()
    rig.control.tick(rig.sample(251))
    assert not rig.send(Op.HEARTBEAT)
    assert rig.control.stop_reason == "supervision_timeout"
