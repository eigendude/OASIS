################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise both campaign participants using native-shaped synthetic reports."""

from __future__ import annotations

import json
from test.test_clear import DRIVER
from test.test_clear import SUPERVISOR
from test.test_reposition import Trip

import pytest

from oasis_control.traction.control import Operation as Op
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.campaign import CRUISE
from oasis_control.train.campaign import Campaign
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.record import Record
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import REVERSE


class Bridge(Trip):
    def __init__(
        self, supervisor: bool = False, x: int = 113, clear: bool = True
    ) -> None:
        super().__init__(supervisor, 5)
        self.plan: Campaign = Campaign("camera", "clear" if clear else "covered")
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.x = x
        self.data[topics.CHECKERBOARD]["data"] = clear
        self.data[topics.METERS[0]]["current"] = 0.28
        self.data[topics.METERS[1]]["current"] = 0.11

    def confirm(self) -> None:
        self.place()
        self.status.update(phase="confirmed")
        self.frame()
        self.frame()

    def ramp(self, measured: float = -2.55) -> None:
        self.drive()
        for i in range(48):
            value: float = max(-0.08 * (i + 1), self.plan.goal)
            self.status.update(
                ramped_voltage=value,
                duty_cycle=value * MOTOR_DUTY_CYCLE_PER_VOLT,
                measured_voltage=max(measured, value),
            )
            self.frame()
            if self.role.reason or self.plan.hold:
                break

    def zero(self) -> None:
        self.status.update(
            requested_voltage=0.0,
            limited_voltage=0.0,
            ramped_voltage=0.0,
            measured_voltage=0.0,
            duty_cycle=0.0,
        )


@pytest.mark.parametrize("supervisor", [False, True])
def test_launch_step_requires_rest_and_both_votes(supervisor: bool) -> None:
    rig: Bridge = Bridge(supervisor)
    rig.confirm()
    assert rig.plan.target == REVERSE and rig.plan.trial == 0
    rig.ramp()
    assert rig.plan.target == 0 and rig.plan.retry and not rig.plan.vote
    rig.zero()
    for _ in range(31):
        assert all(not cmd.voltage for cmd in rig.frame())
    assert rig.plan.vote and not rig.role.reason
    assert rig.plan.level == 1 and not rig.plan.final_vote
    rig.plan.agreed = True
    rig.frame()
    assert rig.plan.target == -3.0 and rig.plan.attempt == 2
    rig.ramp()
    assert rig.role.reason == "launch_envelope_exhausted"
    assert rig.frame() == []


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "issue,expected",
    [
        ("low", "possible_contact_loss"),
        ("high", "high_load_no_progress:"),
        ("borderline", "reverse_start_inconclusive"),
        ("undervoltage", "reverse_start_inconclusive"),
        ("over", "outside_leg_limits"),
    ],
)
def test_never_escalate_on_suspected_fault(
    supervisor: bool, issue: str, expected: str
) -> None:
    rig: Bridge = Bridge(supervisor)
    rig.confirm()
    if issue == "low":
        rig.data[topics.METERS[0]]["current"] = 0.12
        rig.data[topics.METERS[1]]["current"] = 0.05
    if issue == "high":
        rig.data[topics.METERS[0]]["current"] = 0.525
    if issue == "borderline":
        rig.data[topics.METERS[0]]["current"] = 0.41
    if issue == "over":
        rig.drive()
        rig.status.update(measured_voltage=-3.01)
        rig.frame()
    else:
        rig.ramp(-1.9 if issue == "undervoltage" else -2.55)
    assert rig.role.reason.startswith(expected)
    assert not rig.plan.retries and rig.frame() == []


@pytest.mark.parametrize(
    "issue", ["motion", "occlusion", "controller", "lost_camera", "current"]
)
def test_fault_during_recovery_blocks_restart(issue: str) -> None:
    rig: Bridge = Bridge()
    rig.confirm()
    rig.ramp()
    rig.zero()
    assert rig.plan.retry
    if issue == "motion":
        rig.x += 12
    if issue == "occlusion":
        rig.data[topics.CHECKERBOARD]["data"] = False
    if issue == "controller":
        rig.buttons["x"] = True
    if issue == "current":
        rig.data[topics.METERS[1]]["current"] = 0.35
    cmds: list[Request] = []
    for _ in range(4):
        cmds.extend(
            rig.frame("/oasis/station/boxcar_motion" if issue == "lost_camera" else "")
        )
    if issue == "lost_camera":
        assert not rig.role.reason and rig.plan.view.waiting
        assert not rig.plan.retries and not any(r.voltage for r in cmds)
        rig.buttons["x"] = True
        rig.frame()
        assert rig.role.reason == "manual_takeover"
        return
    assert rig.role.reason and rig.plan.retries == 0
    assert cmds[-1].operation == Op.CANCEL and all(not r.voltage for r in cmds)


@pytest.mark.parametrize(
    "clear,x", [(True, 320), (True, 95), (False, 113), (False, 222), (False, 500)]
)
def test_unknown_pose_cannot_launch(clear: bool, x: int) -> None:
    rig: Bridge = Bridge(x=x, clear=clear)
    rig.confirm()
    assert rig.role.reason == "campaign_pose_unknown"
    assert not rig.role.start


def test_full_campaign_counts_only_verified_cycles() -> None:
    rig: Bridge = Bridge()
    rig.confirm()
    for i in range(6):
        if i:
            assert rig.plan.trial == i and rig.plan.forward
            rig.drive()
            for _ in range(6):
                rig.x -= 25
                rig.frame()
            rig.data[topics.CHECKERBOARD]["data"] = True
            rig.frame()
            rig.zero()
            rig.agree()
        assert not rig.plan.forward
        assert rig.plan.goal == (-2.95 if i < 3 else -2.70)
        rig.drive()
        for _ in range(6):
            rig.x += 25
            rig.frame()
            assert rig.plan.target == -CRUISE
            rig.status.update(requested_voltage=-CRUISE, limited_voltage=-CRUISE)
        rig.data[topics.CHECKERBOARD]["data"] = False
        rig.frame()
        rig.zero()
        rig.agree()
    assert rig.role.reason == "repositioned"
    phases: list[str] = [e["phase"] for e in rig.plan.events]
    assert phases.count("trial_complete") == 5 and phases.count("recovered") == 1
    assert phases.count("rest_verified") == 11
    assert not rig.frame()


@pytest.mark.parametrize("leading", [0, 1])
def test_matching_meter_bursts_preserve_scan_identity(leading: int) -> None:
    plan: Campaign = Campaign("camera", "clear")
    plan.active = True
    for i in (leading, 1 - leading):
        for j in range(4):
            assert not plan.load_stop(
                topics.METERS[i], j * 100_000_000, (0.23, 0.10)[i] + 0.01 * j
            )
    assert not plan._unsafe
    assert [pair[0] for pair in plan._pairs] == [j * 100_000_000 for j in range(4)]
    for j, (_, near, far, _) in enumerate(plan._pairs):
        assert near == pytest.approx(0.23 + 0.01 * j)
        assert far == pytest.approx(0.10 + 0.01 * j)


@pytest.mark.parametrize("count", [2, 9])
def test_missing_or_overflowing_meter_scan_prevents_retry(count: int) -> None:
    plan: Campaign = Campaign("camera", "clear")
    plan.active = True
    for i in range(count):
        plan.load_stop(topics.METERS[0], i * 40_000_000, 0.23)
    if count == 2:
        plan.load_stop(topics.METERS[1], 40_000_000, 0.1)
    assert plan._unsafe and not plan.retry


@pytest.mark.parametrize("overlap", [4.5, 2.0, None, float("nan"), True])
def test_shallow_covered_entry_needs_sustained_projection(
    overlap: float | None,
) -> None:

    plan: Campaign = Campaign("camera", "covered")
    for i in range(36):
        stamp = (i + 1) * 66_000_000
        message = {
            "stamp_ns": stamp,
            "x": 222,
            "mm": -31.84,
            "fingerprint": i,
            "recording": True,
            "left_cell_overlap_mm": overlap if i == 20 else 4.5,
        }
        assert not plan.view.update(
            Record(
                MOTION, stamp, {"data": json.dumps(message)}, stamp, publisher="camera"
            ),
            stamp,
            False,
        )
    assert plan.launch(stamp) == ("" if overlap == 4.5 else "campaign_pose_unknown")
