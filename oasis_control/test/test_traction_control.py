################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Disconnected Station with synthetic commands, observations and PS5 input."""

from __future__ import annotations

import math
import time
from dataclasses import replace
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _make_station_input
from test.test_kid_mode import _trigger
from typing import Any

import pytest

from oasis_control.traction.control import TIMEOUT_NS
from oasis_control.traction.control import Command
from oasis_control.traction.control import Limits
from oasis_control.traction.control import Observation
from oasis_control.traction.control import Operation as Op
from oasis_control.traction.reservation import Intent
from oasis_control.train.initialization import Initialization
from oasis_msgs.msg import PeripheralInput


# Separate synthetic endpoints and deliberately short ramps for unit tests
POLICY: Limits = Limits(True, "01" * 16, "02" * 16, 1.5, 20.0, 30.0)


class Rig:
    """Feed both authorizations through the same simulated Station executor."""

    def __init__(self, limits: Limits = POLICY) -> None:
        self.station, _, self.motor = _make_station_input(limits=limits)
        self.control = self.station.control
        self.ns: int = time.monotonic_ns()
        self.condition: int = 0
        self.voltage: float = 0.0
        self.policy: Initialization = Initialization(0.001)
        self.control.gate = self.policy

    def sample(self, ms: int = 0) -> Observation:
        self.ns += ms * 1_000_000 + 1
        self.policy.evidence(self.condition, self.voltage)
        return Observation(self.ns, self.ns, self.station.inhibit)

    def send(
        self,
        op: Op,
        voltage: float = 0,
        *,
        token: str | None = None,
        writer: str = "",
        age: int = 0,
    ) -> bool:
        state: Observation = self.sample()
        supervisor: bool = op in (Op.PERMIT, Op.WITHDRAW)
        if token is None:
            token = (
                self.control.epoch
                if supervisor or op == Op.ACQUIRE
                else self.control.session
            )
        gid: str = writer or (POLICY.supervisor if supervisor else POLICY.driver)
        cmd: Command = Command(op, token, self.ns, voltage, self.ns - age, self.ns, gid)
        return self.control.receive(cmd, state)

    def pad(
        self, a: bool = False, clear: bool = True, address: str = "controller"
    ) -> None:
        state: Observation = self.sample()
        intent: Intent = Intent(
            address, a, clear, state.wall_ns, state.wall_ns, state.now_ns
        )
        now: float = state.now_ns * 1e-9
        assert not self.control.accept_manual(intent, now, now + 0.25, False)

    def reserve(self) -> None:
        if self.control.takeover:
            self.pad()
        self.condition = 0
        assert self.send(Op.PERMIT)
        assert self.send(Op.ACQUIRE)
        assert self.policy.phase == "positioning" and self.motor.pwm == 0

    def confirm(self) -> None:
        self.condition = self.ns
        self.pad()
        self.control.tick(self.sample())
        self.control.tick(self.sample(1))
        assert self.control.owner == "reserved"
        self.pad(a=True)
        self.pad()
        assert self.policy.phase == "confirmed"

    def drive(self) -> None:
        self.reserve()
        self.confirm()
        assert self.send(Op.SET_VOLTAGE, 4)
        assert self.motor.pwm == 0
        self.control.tick(self.sample(50))
        assert self.motor.pwm > 0

    def stopped(self, reason: str) -> None:
        assert self.control.owner == "none"
        assert not self.control.permitted and not self.control.session
        assert self.motor.pwm == self.station.target_voltage == 0
        assert self.control.stop_reason == reason


@pytest.mark.parametrize(
    "policy",
    [
        {"max_voltage": 7.31},
        {"acceleration": 0},
        {"deceleration": -1},
        {"acceleration": math.inf},
        {"max_voltage": math.nan},
        {"driver": ""},
        {"driver": "00" * 16},
        {"driver": POLICY.supervisor},
    ],
)
def test_invalid_startup_policy(policy: dict[str, Any]) -> None:
    with pytest.raises(ValueError):
        replace(POLICY, **policy)


def test_disabled_and_authorization() -> None:
    rig: Rig = Rig(Limits())
    assert not rig.send(Op.PERMIT)
    assert rig.control.reason == "disabled"
    rig = Rig()
    assert not rig.send(Op.ACQUIRE)
    assert rig.control.reason == "no_supervision"
    assert not rig.send(Op.PERMIT, writer=POLICY.driver)
    assert not rig.send(Op.ACQUIRE, writer=POLICY.supervisor)
    assert not rig.send(Op.PERMIT, writer="other")
    assert rig.control.reason == "unauthorized"
    assert not rig.send(Op.PERMIT, token="old")
    assert rig.control.reason == "wrong_epoch"
    rig.drive()
    assert not rig.send(Op.ACQUIRE, writer="other")
    assert rig.control.owner == "autonomous"
    assert not rig.send(Op.SET_VOLTAGE, -2, writer="other")
    rig.stopped("unauthorized")


@pytest.mark.parametrize("op", [Op.RELEASE, Op.CANCEL, Op.WITHDRAW])
def test_immediate_zero_and_no_reuse(op: Op) -> None:
    rig: Rig = Rig()
    rig.drive()
    epoch: str = rig.control.epoch
    session: str = rig.control.session
    assert rig.send(op)
    rig.stopped(op.name.lower())
    assert epoch != rig.control.epoch
    assert not rig.send(Op.ACQUIRE, token=epoch)
    assert not rig.send(Op.SET_VOLTAGE, 1, token=session)
    rig.drive()
    assert rig.control.session != session
    assert not rig.send(Op.HEARTBEAT, token=session)
    rig.stopped("wrong_session")


@pytest.mark.parametrize(
    ("renew", "reason"),
    [
        ((Op.PERMIT, Op.HEARTBEAT), "command_timeout"),
        ((Op.PERMIT, Op.SET_VOLTAGE), "heartbeat_timeout"),
        ((Op.SET_VOLTAGE, Op.HEARTBEAT), "supervision_timeout"),
    ],
)
def test_independent_expiry(renew: tuple[Op, Op], reason: str) -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.sample(100)
    for operation in renew:
        assert rig.send(operation, 1 if operation == Op.SET_VOLTAGE else 0)
    rig.control.tick(rig.sample(100))
    rig.stopped(reason)
    assert not rig.send(Op.HEARTBEAT)
    assert not rig.send(Op.SET_VOLTAGE, 1)


def test_deadline_includes_transit_and_is_checked_before_renewal() -> None:
    rig: Rig = Rig()
    assert rig.send(Op.PERMIT)
    assert rig.send(Op.ACQUIRE)
    rig.confirm()
    rig.sample(200)
    rig.pad()
    assert rig.send(Op.SET_VOLTAGE, 1, age=190_000_000)
    assert rig.send(Op.HEARTBEAT)
    assert rig.send(Op.PERMIT)
    rig.control.tick(rig.sample(25))
    assert rig.motor.pwm > 0
    rig.sample(35)
    assert not rig.send(Op.SET_VOLTAGE, 1)
    rig.stopped("command_timeout")


@pytest.mark.parametrize(
    "error",
    [
        "duplicate",
        "source",
        "future",
        "age",
        "sequence",
        "nan",
        "inf",
        "unknown",
        "nonzero",
        "identity",
    ],
)
def test_invalid_command_revokes_before_next_tick(error: str) -> None:
    rig: Rig = Rig()
    rig.drive()
    cmd: Command | None = rig.control.command
    assert cmd is not None
    now: Observation = rig.sample()
    changes: dict[str, Command] = {
        "duplicate": cmd,
        "source": replace(cmd, source_ns=rig.ns - TIMEOUT_NS),
        "future": replace(cmd, stamp_ns=rig.ns + 1),
        "age": replace(cmd, stamp_ns=rig.ns - TIMEOUT_NS),
        "sequence": replace(cmd, stamp_ns=rig.ns, source_ns=rig.ns, sequence=1),
        "nan": replace(
            cmd, stamp_ns=rig.ns, source_ns=rig.ns, sequence=rig.ns, voltage=math.nan
        ),
        "inf": replace(
            cmd, stamp_ns=rig.ns, source_ns=rig.ns, sequence=rig.ns, voltage=math.inf
        ),
        "unknown": Command(88, cmd.token, rig.ns, 0, rig.ns, rig.ns, cmd.writer),
        "nonzero": Command(
            Op.HEARTBEAT, cmd.token, rig.ns, 1, rig.ns, rig.ns, cmd.writer
        ),
        "identity": replace(cmd, writer=""),
    }
    assert not rig.control.receive(changes[error], now)
    rig.stopped(rig.control.reason)


@pytest.mark.parametrize(
    "fault",
    [
        "driver_fault",
        "feedback_stale",
        "not_ready",
        "manual_mode",
        "neutral_required",
        "estop",
    ],
)
def test_inhibits_block_and_revoke(fault: str) -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.control.tick(replace(rig.sample(), inhibit=fault))
    rig.stopped(fault)
    rig.control.tick(rig.sample())
    assert rig.motor.pwm == 0


@pytest.mark.parametrize("jump", [-20_000_000, 20_000_000, 0])
def test_wall_clock_steps_and_transient_faults(jump: int) -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.control.tick(replace(rig.sample(), wall_ns=rig.ns + jump, faults=int(not jump)))
    rig.stopped("clock_jump" if jump else "hardware_fault")


def test_symmetric_limits_and_reversal_zero_for_one_tick() -> None:
    rig: Rig = Rig()
    rig.drive()
    assert rig.station.target_voltage == pytest.approx(1.0)
    assert rig.control.output.limited == 1.5
    rig.control.tick(rig.sample(50))
    assert rig.station.target_voltage == 1.5
    assert rig.send(Op.SET_VOLTAGE, -5)
    assert rig.control.output.limited == -1.5
    rig.control.tick(rig.sample(25))
    assert rig.station.target_voltage == pytest.approx(0.75)
    rig.control.tick(rig.sample(25))
    assert rig.motor.pwm == 0 and not rig.motor.direction
    rig.control.tick(rig.sample(25))
    assert rig.station.target_voltage == pytest.approx(-0.5)
    assert rig.motor.direction
    assert rig.send(Op.SET_VOLTAGE, 0)
    rig.control.tick(rig.sample(25))
    assert rig.motor.pwm == 0 and rig.control.session


def test_takeover_consumes_held_input_and_requires_new_neutral() -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.station._on_peripheral_input(_input_message())
    assert rig.control.session
    for _ in range(2):
        rig.station._on_peripheral_input(
            _input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)])
        )
        rig.stopped("manual_takeover")
        assert rig.station.awaiting_neutral
        assert not rig.send(Op.PERMIT)
    rig.station._on_peripheral_input(_input_message())
    assert not rig.station.awaiting_neutral
    rig.station._on_peripheral_input(
        _input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)])
    )
    assert rig.control.owner == "manual"
    assert rig.send(Op.PERMIT)
    assert rig.send(Op.ACQUIRE)
    assert rig.control.owner == "manual"
    assert rig.motor.pwm > 0


@pytest.mark.parametrize("button", [False, True])
def test_estop_and_only_manual_clear(button: bool) -> None:
    rig: Rig = Rig()
    rig.drive()
    if button:
        rig.station._on_peripheral_input(_input_message([_button("b")]))
    else:
        rig.station.engage_estop("synthetic")
    rig.stopped("estop")
    rig.station.engage_estop("repeat")
    assert rig.station.estop
    assert not rig.send(Op.PERMIT)
    rig.station._on_peripheral_input(_input_message())
    rig.station._on_peripheral_input(_input_message([_button("b")]))
    assert not rig.station.estop and rig.station.awaiting_neutral
    assert not rig.send(Op.PERMIT)
    assert rig.motor.pwm == 0


def test_another_pad_cannot_clear_takeover_but_can_engage_estop() -> None:
    rig: Rig = Rig()
    rig.drive()
    rig.station._on_peripheral_input(_input_message([_button("a")]))
    rig.stopped("manual_takeover")
    rig.station._joysticks["other"] = "game.controller.default"
    other: PeripheralInput = _input_message()
    other.address = "other"
    rig.station._on_peripheral_input(other)
    assert rig.station.awaiting_neutral and not rig.send(Op.PERMIT)
    other = _input_message([_button("b")])
    other.address = "other"
    rig.station._on_peripheral_input(other)
    assert rig.station.estop and not rig.control.session


def test_disconnect_during_takeover_does_not_restore_lease() -> None:
    rig: Rig = Rig()
    rig.drive()
    old: str = rig.control.session
    msg: PeripheralInput = _input_message([_button("a")])
    rig.station._on_peripheral_input(msg)
    rig.control.disconnect(msg.address)
    assert rig.station.awaiting_neutral
    rig.station._on_peripheral_input(_input_message())
    assert not rig.station.awaiting_neutral
    assert not rig.send(Op.SET_VOLTAGE, 1.0, token=old)
    rig.stopped("manual_takeover")


def test_sustained_renewals_then_dropped_heartbeat() -> None:
    rig: Rig = Rig()
    rig.drive()
    for _ in range(20):
        rig.pad()
        rig.control.tick(rig.sample(50))
        assert rig.motor.pwm > 0
        assert rig.send(Op.PERMIT)
        assert rig.send(Op.HEARTBEAT)
        assert rig.send(Op.SET_VOLTAGE, 1.0)
    for _ in range(2):
        rig.pad()
        rig.control.tick(rig.sample(100))
        assert rig.send(Op.PERMIT)
        assert rig.send(Op.SET_VOLTAGE, 1.0)
    rig.control.tick(rig.sample(50))
    rig.stopped("heartbeat_timeout")


def test_stop_without_release_and_expire() -> None:
    rig: Rig = Rig(
        Limits(True, POLICY.driver, POLICY.supervisor, 1.5, 20.0, 30.0, True)
    )
    rig.drive()
    token: str = rig.control.session
    assert rig.send(Op.SET_VOLTAGE, 0)
    assert not rig.motor.pwm and not rig.control.output.voltage
    assert rig.control.session == token and rig.control.owner == "autonomous"
    for _ in range(3):
        rig.sample(90)
        rig.pad()
        if not rig.send(Op.PERMIT):
            break
        assert rig.send(Op.HEARTBEAT)
    rig.stopped("command_timeout")


def test_single_preapproved_session() -> None:
    rig: Rig = Rig()
    rig.policy = Initialization(0.001, preapproved=True)
    rig.control.gate = rig.policy
    rig.reserve()
    rig.condition = rig.ns
    for _ in range(5):
        rig.pad()
        assert rig.send(Op.PERMIT)
        assert rig.send(Op.HEARTBEAT)
        rig.control.tick(rig.sample(90))
    assert rig.policy.authorized_ns and not rig.motor.pwm
    rig.pad(a=True)
    rig.stopped("manual_takeover")
    rig.pad()
    assert rig.send(Op.PERMIT)
    assert rig.send(Op.ACQUIRE)
    assert not rig.send(Op.HEARTBEAT)
    rig.stopped("authorization_consumed")


@pytest.mark.parametrize("direction", [0, 1, -1])
@pytest.mark.parametrize("loss", ["driver", "supervisor", "ros", "stale", "conductor"])
def test_restart_with_saved_command(direction: int, loss: str) -> None:
    """Lose one participant after acquiring. Exercise both polarities and idle."""
    rig: Rig = Rig()
    rig.reserve()
    rig.confirm()
    assert rig.send(Op.SET_VOLTAGE, direction)
    rig.control.tick(rig.sample(50))
    assert (rig.station.target_voltage > 0) == (direction > 0)
    assert (rig.station.target_voltage < 0) == (direction < 0)
    token: str = rig.control.session
    epoch: str = rig.control.epoch
    if loss == "conductor":
        rig = Rig()
    elif loss == "ros":
        rig.control.tick(rig.sample(251))
    elif loss == "stale":
        assert not rig.send(Op.SET_VOLTAGE, 1, age=TIMEOUT_NS)
    else:
        op: Op = Op.PERMIT if loss == "supervisor" else Op.HEARTBEAT
        assert not rig.send(op, writer="03" * 16)
        # The surviving process cannot renew both roles
        rig.control.tick(rig.sample(251))
    assert not rig.control.session and not rig.motor.pwm
    assert not rig.send(Op.PERMIT, token=epoch)
    assert not rig.send(Op.SET_VOLTAGE, 1, token=token)
    rig.control.tick(rig.sample(10))
    assert not rig.motor.pwm and not rig.control.permitted


@pytest.mark.parametrize("replacement", ["controller", "peripheral.joystick/2"])
def test_pad_transport_change_preserves_stop_and_rearms_at_neutral(
    replacement: str,
) -> None:
    """USB and Bluetooth may reuse the address or enumerate a new one."""
    rig: Rig = Rig()
    rig.drive()
    old: str = rig.control.session
    rig.control.disconnect("controller")
    rig.stopped("operator_disconnected")
    rig.station._joysticks[replacement] = "game.controller.default"

    def report(msg: PeripheralInput) -> None:
        msg.address = replacement
        rig.station._on_peripheral_input(msg)

    report(_input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)]))
    assert rig.station.awaiting_neutral and rig.motor.pwm == 0
    report(_input_message())
    assert not rig.station.awaiting_neutral
    assert not rig.send(Op.SET_VOLTAGE, 1.0, token=old)
    assert not rig.control.session and not rig.motor.pwm
    report(_input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)]))
    assert rig.control.owner == "manual" and rig.motor.pwm > 0
    report(_input_message([_button("b")]))
    assert rig.station.estop and not rig.motor.pwm
    rig.control.disconnect(replacement)
    report(_input_message())
    assert rig.station.estop and not rig.motor.pwm


@pytest.mark.parametrize("action", ["manual", "b", "expired", "other"])
def test_neutral_release_keeps_just_the_fresh_owner_token(action: str) -> None:
    rig = Rig(Limits())
    pad = rig.station._on_peripheral_input
    pad(_input_message())
    drive = _input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)])
    pad(drive)
    assert rig.control.owner == "manual" and rig.motor.pwm > 0
    pad(_input_message())
    assert rig.motor.pwm == 0
    manual = rig.control.manual
    deadline = manual.deadline
    start = time.monotonic_ns()
    manual.release_idle(start, start + TIMEOUT_NS, 1_000_000)
    assert rig.control.owner == "manual"
    manual.release_idle(start + 1_000_000, start + TIMEOUT_NS, 1_000_000)
    assert rig.control.owner == "none"
    assert manual.neutral == {drive.address: deadline}
    if action == "manual":
        pad(_input_message([_button("a")], triggers=[_trigger("righttrigger", 0.5)]))
        assert rig.control.owner == "manual" and rig.motor.pwm > 0
    elif action == "b":
        pad(_input_message([_button("b")]))
        assert rig.station.estop and rig.motor.pwm == 0
    else:
        address = "other" if action == "other" else drive.address
        now = deadline if action == "expired" else deadline - 0.1
        assert not manual.accept(address, False, now, now + 0.25, False)
        assert rig.control.owner == "none"


@pytest.mark.parametrize("gap", ["none", "input", "invalid", "feedback", "watchdog"])
def test_idle_requires_uninterrupted_fresh_evidence(gap: str) -> None:
    manual = Rig(Limits()).control.manual
    assert not manual.accept("desk", True, 0.0, 0.25, False)
    assert manual.accept("desk", False, 0.01, 0.26, False)
    for step in range(31):
        now = step * 100_000_000 + 100_000_000
        seconds = now * 1e-9
        if step == 10:
            if gap == "input":
                assert manual.accept("desk", False, seconds, seconds + 0.25, False)
            elif gap == "invalid":
                manual.interrupt_idle()
            elif gap == "watchdog":
                assert manual.expire(manual.deadline)
                assert not manual.accept("desk", True, seconds, seconds + 0.25, False)
                assert manual.accept("desk", False, seconds, seconds + 0.25, False)
        manual.deadline = seconds + 0.25
        assert manual.accept("desk", True, seconds, manual.deadline, False)
        ttl = 100_000_000 if step == 9 and gap == "feedback" else TIMEOUT_NS
        manual.release_idle(now, now + ttl, Initialization().dwell_ns)
        if step == (20 if gap == "none" else 30):
            assert manual.owner == ""
            return
        assert manual.owner == "desk"


def test_motor01_rolling_grant_to_output() -> None:
    """Exercise the real slew, clamp and PWM conversion without ROS traffic."""
    from oasis_control.train.grant import Grant
    from oasis_control.train.pace import Pace

    p = Pace("01", 0, 2830, 2830, 0, 0, (3072, 3262))
    g = Grant(
        "3" * 32,
        10**9,
        "live",
        POLICY.driver,
        POLICY.supervisor,
        "4" * 32,
        "covered",
        True,
        p.wire,
    )
    rig = Rig(g.limits)
    rig.reserve()
    rig.confirm()
    for v, count in [(2.83, 59), (3.072, 64), (3.262, 68)]:
        for _ in range(62):
            rig.pad()
            assert rig.send(Op.PERMIT)
            assert rig.send(Op.HEARTBEAT)
            assert rig.send(Op.SET_VOLTAGE, v)
            rig.control.tick(rig.sample(50))
        assert rig.control.output.limited == v
        assert int(rig.motor.pwm * 1023) == count
    assert rig.send(Op.SET_VOLTAGE, 5)
    assert rig.control.output.limited == 3.262
    assert rig.send(Op.SET_VOLTAGE, -5)
    assert rig.control.output.limited == -3.0
    assert rig.send(Op.WITHDRAW)
    assert rig.motor.pwm == 0


def wireless_run() -> Rig:
    r = Rig()
    r.policy = Initialization(0.001, preapproved=True, optional_pad=True)
    r.control.gate = r.policy
    r.reserve()
    r.condition = r.ns
    for _ in range(6):
        assert r.send(Op.PERMIT) and r.send(Op.HEARTBEAT)
        r.control.tick(r.sample(80))
    assert r.policy.phase == "confirmed"
    assert r.send(Op.SET_VOLTAGE, 2.2)
    r.control.tick(r.sample(50))
    assert r.motor.pwm > 0
    return r


def test_wireless_disconnect_is_not_a_motion_lease() -> None:
    r = wireless_run()
    session = r.control.session
    r.pad()
    r.control.disconnect("controller")
    r.pad(clear=False)
    for _ in range(900):
        assert r.send(Op.PERMIT) and r.send(Op.HEARTBEAT)
        assert r.send(Op.SET_VOLTAGE, 2.2)
        r.control.tick(r.sample(100))
        assert r.control.session == session and r.motor.pwm > 0
    assert [e.reason for e in r.policy.events if e.reason.startswith("controller_")][
        -2:
    ] == ["controller_online", "controller_unavailable"]
    r.pad(clear=False)
    r.pad(clear=False)
    assert r.motor.pwm > 0
    r.pad()
    r.pad(clear=False)
    r.stopped("manual_takeover")
    assert r.control.takeover


@pytest.mark.parametrize(
    "op,reason",
    [
        (Op.PERMIT, "supervision_timeout"),
        (Op.SET_VOLTAGE, "command_timeout"),
        (Op.HEARTBEAT, "heartbeat_timeout"),
    ],
)
def test_optional_pad_keeps_leases(op: Op, reason: str) -> None:
    r = wireless_run()
    for _ in range(4):
        for other in (Op.HEARTBEAT, Op.PERMIT, Op.SET_VOLTAGE):
            if other != op:
                assert r.send(other, 2.2 if other == Op.SET_VOLTAGE else 0)
        r.control.tick(r.sample(70))
        if not r.control.session:
            break
    r.stopped(reason)


@pytest.mark.parametrize("button", [True, False])
def test_optional_pad_stop(button: bool) -> None:
    r = wireless_run()
    if button:
        r.station._on_peripheral_input(_input_message([_button("b")]))
    else:
        r.station.engage_estop("independent service")
    r.stopped("estop")
    assert r.station.estop


def test_park_does_not_require_a_pad_to_readmit() -> None:
    r = wireless_run()
    assert r.send(Op.SET_VOLTAGE, 0)
    r.control.tick(r.sample(100))
    assert r.send(Op.RELEASE)
    r.stopped("release")
    assert not r.control.takeover and not r.control.manual.neutral
    r.pad(clear=False)
    assert r.control.owner == "none"
