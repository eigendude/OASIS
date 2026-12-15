################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Two independent roles must each see new load evidence before relaunch."""

from __future__ import annotations

import json
from pathlib import Path
from test.test_clear import DRIVER
from test.test_clear import SUPERVISOR
from test.test_flying import Flight

import pytest

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.grant import Grant
from oasis_control.train.grant import accept
from oasis_control.train.grant import issue_lap
from oasis_control.train.outcome import outcome
from oasis_control.train.recovery import PROBE_NS
from oasis_control.train.recovery import ContactCheck
from oasis_control.train.recovery import Recovery


def test_recovery_binding(tmp_path: Path) -> None:
    epoch = "1" * 32
    active = tmp_path / (("2" * 32) + ".active")
    assert Recovery.read(active) is None
    (tmp_path / "epoch").write_text(epoch)
    events: list[dict[str, object]] = [
        {"event": "station", "epoch": epoch},
        {"event": "sequence", "phase": "forward", "position_mm": 7.1},
        {
            "event": "finished",
            "reason": "possible_contact_loss",
            "zero_requested": True,
            "measured_near_zero": True,
            "board_visible": False,
        },
    ]
    for name in ("test.log", "supervise.log"):
        (tmp_path / name).write_text("\n".join(map(json.dumps, events)))
    probe = Recovery.after_loss(tmp_path, -0.75)
    tmp_path.chmod(0o700)
    grant = Grant(
        active.stem, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True
    )
    for missing in (None, 30.0):
        with pytest.raises(ValueError):
            issue_lap(
                tmp_path,
                grant,
                20,
                experiment="flying",
                recover_from=tmp_path,
                position_mm=missing,
            )
        assert not active.with_suffix(".pending").exists()
        assert not (tmp_path / (epoch + ".probe")).exists()
    issue_lap(
        tmp_path,
        grant,
        20,
        experiment="flying",
        recover_from=tmp_path,
        position_mm=-0.75,
    )
    assert accept(tmp_path, grant.epoch, 30, True) == grant
    assert Recovery.read(active) == probe
    with pytest.raises(FileExistsError):
        probe.bind(tmp_path / (("3" * 32) + ".active"))
    with pytest.raises(ValueError):
        Recovery.after_loss(tmp_path, 30.0)
    for key, value in [
        ("zero_requested", False),
        ("board_visible", True),
        ("measured_near_zero", False),
        ("reason", "contact_unverified"),
    ]:
        data = [*events[:-1], {**events[-1], key: value}]
        (tmp_path / "supervise.log").write_text("\n".join(map(json.dumps, data)))
        with pytest.raises(ValueError):
            Recovery.after_loss(tmp_path, -0.75)
    inconsistent = [events[0], {**events[1], "position_mm": 3.8}, events[-1]]
    (tmp_path / "supervise.log").write_text("\n".join(map(json.dumps, inconsistent)))
    with pytest.raises(ValueError):
        Recovery.after_loss(tmp_path, -0.75)
    events[1].update(recovery_from="earlier")
    (tmp_path / "supervise.log").write_text("\n".join(map(json.dumps, events)))
    with pytest.raises(ValueError):
        Recovery.after_loss(tmp_path, -0.75)


def test_check_unique_scans() -> None:
    check = ContactCheck(Recovery("previous", 0.0, "1" * 32))
    status = {"ramped_voltage": 1.45, "measured_voltage": 1.24}
    for stamp in (1, 1, 1):
        assert not check.observe(status, (stamp, 0.085, 0.075), 1_500_000_000, 1.0)
    assert not check.passed
    assert not check.observe(status, (2, 0.121, 0.049), 1_600_000_000, 1.0)
    assert not check.observe(status, (3, 0.085, 0.075), 1_700_000_000, 1.0)
    assert not check.passed
    assert (
        check.observe(status, (4, 0.085, 0.075), 1_800_000_000, 3.1)
        == "contact_unverified"
    )


@pytest.mark.parametrize("supervising", [True, False])
@pytest.mark.parametrize("response", ["idle", "loaded", "changed"])
def test_restrict_ramp(supervising: bool, response: str) -> None:
    t = Flight(supervising)
    t.plan.check = ContactCheck(
        Recovery("previous", 0.0 if response == "changed" else -12.0, "1" * 32)
    )
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if response == "changed":
        assert t.role.reason == "recovery_pose_changed"
        return
    assert t.plan.target == 1.50
    # A healthy camera and a delayed callback cannot extend a probe.
    last = t.plan.view.until
    deadline = t.plan.launched + PROBE_NS
    t.plan.view.until = deadline + 1
    assert t.plan.expired(deadline - 1) == ""
    assert t.plan.expired(deadline) == "contact_unverified"
    t.plan.view.until = last
    t.currents(*((0.082, 0.074) if response == "loaded" else (0.121, 0.049)))
    for i in range(1, 28):
        v = min(1.5, i * 0.08)
        t.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=1.5,
            limited_voltage=1.5,
            ramped_voltage=v,
            measured_voltage=v * 0.92,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        requests = t.frame()
        if response == "idle":
            assert all(r.voltage <= 1.5 for r in requests)
        if t.role.reason or t.plan.target > 1.5:
            break
    if response == "idle":
        assert t.role.reason == "contact_unverified"
        assert outcome(t.role.reason, verified=True)["failure_class"] == "safety"
    else:
        assert not t.role.reason
        assert t.plan.target == 2.2
        assert t.plan.check.passed
