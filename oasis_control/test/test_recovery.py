################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Pickup loss does not require stopped wheels. Handoff requires zero output."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import pytest

from oasis_control.train import topics
from oasis_control.train.grant import Grant
from oasis_control.train.grant import issue
from oasis_control.train.grant import issue_lap
from oasis_control.train.pace import Pace
from oasis_control.train.recovery import Handoff
from oasis_control.train.recovery import Loss
from oasis_control.train.recovery import Pickup


ON: dict[str, Any] = {
    "requested_voltage": 2.2,
    "ramped_voltage": 1.4,
    "duty_cycle": 0.03,
    "measured_voltage": 1.0,
    "feedback_fresh": True,
    "permitted": True,
    "phase": "running",
}
S, F = topics.METERS


def pair(
    p: Pickup, i: int, a: float = 0.115, b: float = 0.050, s: dict[str, Any] = ON
) -> None:
    t = i * 100_000_000
    p.observe(S, t, a, t + 10, s)
    p.observe(F, t, b, t + 20, s)


def test_loss_requires_consecutive_paired_drive() -> None:
    p = Pickup(("01",))
    pair(p, 1)
    pair(p, 1)
    pair(p, 2, s=dict(ON, duty_cycle=0.0))
    pair(p, 3)
    pair(p, 6)
    p.observe(S, 700_000_000, 0.114, 700_000_015, ON)
    p.observe(F, 710_000_000, 0.049, 710_000_015, ON)
    pair(p, 8)
    assert not p.loss
    pair(p, 9)
    assert p.loss and p.loss.motor == "01" and p.loss.stamp_ns == 900_000_000


@pytest.mark.parametrize(
    "key",
    [
        "permitted",
        "feedback_fresh",
        "measured_voltage",
        "requested_voltage",
        "ramped_voltage",
        "duty_cycle",
    ],
)
def test_no_drive_evidence(key: str) -> None:
    p = Pickup(("01",))
    for i in range(1, 10):
        pair(p, i, s={**ON, key: 0})
    assert not p.loss


def test_redistribution_and_no_motor_attribution() -> None:
    p = Pickup(("01", "06"))
    for i in range(1, 20):
        pair(p, i, *((0.08, 0.16) if i % 2 else (0.18, 0.05)))
    assert p.verified and not p.loss
    pair(p, 20)
    pair(p, 21)
    assert p.loss and p.loss.motor is None and p.loss.reason == "track_load_loss"


def test_independent_motor_evidence() -> None:
    p = Pickup(("01", "06"))
    pair(p, 1, 0.18, 0.07)
    pair(p, 2, 0.19, 0.09)
    p.individual("02", 3, 4, ON)
    p.individual("06", 3, 300_000_004, ON)
    p.individual("06", 3, 4, dict(ON, permitted=False))
    assert not p.loss
    p.individual("06", 300_000_000, 300_000_001, ON)
    assert p.loss and p.loss.motor == "06"


def test_one_notice_no_probe_and_normal_reseat(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    loss = Loss(1, "01", "paired_feeders", 0.115, 0.050)
    h = Handoff("1" * 32, 81.0, loss)
    h.block(tmp_path)
    peer = Handoff.read(tmp_path)
    peer.block(tmp_path)
    assert not h.notify_once(tmp_path, released=False)
    assert peer.notify_once(tmp_path, released=True)
    assert not h.notify_once(tmp_path, released=True)
    g = Grant("2" * 32, 90, "live", "3" * 32, "4" * 32, "5" * 32, "covered", True)
    with pytest.raises(ValueError):
        issue(tmp_path, g, 20)
    with pytest.raises(ValueError):
        issue_lap(tmp_path, g, 20, experiment="flying")
    now = time.time_ns()

    def frames(mm: float) -> list[dict[str, Any]]:
        return [
            {
                "stamp_ns": now - i * 66_666_667,
                "mm": mm,
                "exit_mm": -110.0,
                "x": 445,
                "rail_version": 1,
            }
            for i in range(32, -1, -1)
        ]

    # L77 lost the freshness window between preflight and grant preparation.
    # The next fresh observation must still be able to use the idle epoch.
    with pytest.raises(ValueError, match="newly settled"):
        issue_lap(
            tmp_path,
            g,
            20,
            experiment="flying",
            park_after=4,
            pace=Pace("01", 0, 2785, 2785, 0, 0, (2627,)),
            reseated=frames(52.0)[:-4],
        )
    assert not list(tmp_path.glob(g.epoch + ".*"))
    for invalid in [frames(80.0), frames(74.0), frames(52.0)[:-12], frames(52.0)[::2]]:
        with pytest.raises(ValueError):
            issue_lap(tmp_path, g, 20, experiment="flying", reseated=invalid)
    assert (tmp_path / "pickup.hold").exists()
    expired = Grant("7" * 32, 90, "live", "3" * 32, "4" * 32, "5" * 32, "covered", True)
    with pytest.raises(ValueError):
        issue_lap(tmp_path, expired, 91, experiment="flying", reseated=frames(52.0))
    assert Handoff.read(tmp_path) == h
    issue_lap(tmp_path, g, 20, experiment="flying", park_after=4, reseated=frames(52.0))
    assert not (tmp_path / "pickup.hold").exists()
    assert (tmp_path / (g.epoch + ".reseat")).read_text() == "52.0"
    assert (tmp_path / (g.epoch + ".pending")).read_text() == g.line


@pytest.mark.parametrize(
    "fault", ["", "stationary", "stale", "repeat", "unmatched", "wrong_pose"]
)
def test_single_witnessed_pickup_recheck(tmp_path: Path, fault: str) -> None:
    tmp_path.chmod(0o700)
    now = time.time_ns()
    scan = now - 6_000_000_000
    prior = tmp_path / "prior"
    prior.mkdir()
    h = Handoff("1" * 32, 42.0, Loss(scan, "01", "paired_feeders", 0.115, 0.055))
    h.block(tmp_path)
    g = Grant("2" * 32, 90, "live", "3" * 32, "4" * 32, "5" * 32, "covered", True)
    (prior / "epoch").write_text(h.epoch)
    (prior / "post-idle.epoch").write_text(g.epoch)
    if fault == "repeat":
        (tmp_path / (h.epoch + ".previous-loss")).touch()
    for label in ("test", "supervise"):
        records = [
            {
                "event": "sequence",
                "phase": "forward",
                "launch_v": 2.2,
                "trial": 1,
                "received_ns": scan - 1900000000,
                "start_mm": 42 if fault == "stationary" else 50,
                "x": 433,
            },
            {
                "event": "pickup_evidence",
                "scan_ns": scan + int(fault == "unmatched" and label == "test"),
                "received_ns": scan + 20000000,
                "source": "paired_feeders",
                "motor": "01",
                "rear_mm": 42,
            },
            {
                "event": "feeder_summary",
                "phase": "forward",
                "camera_ns": scan - (300000000 if fault == "stale" else 1),
                "progress_mm": 8,
                "target_v": 2.2,
                "bridge": False,
            },
            {
                "event": "finished",
                "reason": "pickup_loss",
                "zero_requested": True,
                "measured_near_zero": True,
            },
        ]
        (prior / (label + ".log")).write_text("\n".join(map(json.dumps, records)))
    frames = [
        {
            "stamp_ns": now - i * 66666667,
            "rail_version": 1,
            "mm": 46.0 if fault == "wrong_pose" else 42.0,
            "x": 412,
            "exit_mm": -110.0,
        }
        for i in range(32, -1, -1)
    ]

    def admit() -> None:
        issue_lap(
            tmp_path,
            g,
            20,
            experiment="flying",
            park_after=2,
            pace=Pace("01", 0, 2627, 2627, 0, 0),
            reseated=frames,
            recheck=prior,
        )

    if fault:
        with pytest.raises(ValueError):
            admit()
        assert (
            Handoff.read(tmp_path) == h
            and not (tmp_path / (g.epoch + ".pending")).exists()
        )
    else:
        admit()
        assert (tmp_path / (g.epoch + ".recheck")).read_text() == h.epoch
        assert (tmp_path / (g.epoch + ".previous-loss")).exists()


def test_small_reseat_needs_correlated_flow_and_epoch(tmp_path: Path) -> None:
    import json

    h = Handoff("1" * 32, 60.1, Loss(1, "01", "paired_feeders", 0.114, 0.055))
    epoch = "2" * 32
    frames = [{"x": 454, "mm": 58.2, "stamp_ns": n + 4} for n in range(30)]
    path = tmp_path / (h.epoch + ".body-shift")
    assert not h.witnessed_shift(tmp_path, epoch, frames)
    d = {
        "from_epoch": h.epoch,
        "idle_epoch": epoch,
        "before_ns": 2,
        "after_ns": 3,
        "from_x": 458,
        "to_x": 454,
        "from_mm": 59.7,
        "to_mm": 58.2,
        "body_points": 399,
        "wall_points": 42,
        "wall_dx": -0.08,
        "body_dx": -4.67,
        "body_dy": 0.24,
    }
    path.write_text(json.dumps(d))
    assert h.witnessed_shift(tmp_path, epoch, frames)
    assert not h.witnessed_shift(tmp_path, "3" * 32, frames)
    for change in (
        {"wall_dx": -4},
        {"body_dx": 0},
        {"to_x": 458},
        {"body_points": 1},
        {"after_ns": 5},
    ):
        path.write_text(json.dumps(dict(d, **change)))
        assert not h.witnessed_shift(tmp_path, epoch, frames)


@pytest.mark.parametrize(
    "fault",
    [
        "",
        "stale",
        "other",
        "old",
        "unreleased",
        "repeat",
        "intervention",
        "new_epoch",
        "no_report",
    ],
)
def test_operator_witnessed_drive(tmp_path: Path, fault: str) -> None:
    tmp_path.chmod(0o700)
    now = time.time_ns()
    scan = now - 9_000_000_000
    prior, study, current = (tmp_path / n for n in ("l95", "q" + "a" * 16, "l96"))
    for folder in (prior, study, current):
        folder.mkdir()
    h = Handoff("1" * 32, 49.6, Loss(scan, "01", "paired_feeders", 0.106, 0.058))
    h.block(tmp_path)
    g = Grant("2" * 32, 90, "live", "3" * 32, "4" * 32, "5" * 32, "covered", True)
    (prior / "epoch").write_text(h.epoch)
    (prior / "post-idle.epoch").write_text(
        "f" * 32 if fault == "new_epoch" else g.epoch
    )
    (current / "queue-ticket").write_text(study.name + " none")
    (study / "attempts").write_text("l96\nl97" if fault == "repeat" else "l96")
    report = {
        "after": "l94" if fault == "other" else prior.name,
        "reported_ns": scan if fault == "old" else scan + 1_000_000_000,
    }
    (study / "plan.json").write_text(
        json.dumps({"operator_motion": report, "motor": "01"})
    )
    roles = {}
    for name in ("test", "supervise"):
        reason = (
            "manual_takeover"
            if fault == "intervention" and name == "test"
            else "pickup_loss"
        )
        roles[name] = {"zero": True, "reason": reason}
        events = [
            {
                "event": "pickup_evidence",
                "scan_ns": scan,
                "motor": "01",
                "source": "paired_feeders",
            },
            {
                "event": "finished",
                "reason": reason,
                "zero_requested": True,
                "measured_near_zero": True,
                "received_ns": scan + 500_000_000,
            },
        ]
        (prior / (name + ".log")).write_text("\n".join(map(json.dumps, events)))
    verdict = {
        "attempt": prior.name,
        "released": fault != "unreleased",
        "needs_nudge": False,
        "roles": roles,
    }
    (prior / "mission-result.json").write_text(json.dumps(verdict))
    frames = [
        {
            "stamp_ns": now - i * 66666667 - (300000000 if fault == "stale" else 0),
            "rail_version": 1,
            "mm": 49.6,
            "x": 431,
            "exit_mm": -110.0,
        }
        for i in range(32, -1, -1)
    ]

    def admit() -> None:
        issue_lap(
            tmp_path,
            g,
            20,
            experiment="flying",
            park_after=2,
            pace=Pace("01", 0, 2627, 2627, 0, 0),
            reseated=frames,
            operator=None if fault == "no_report" else (prior, study),
        )

    if fault:
        with pytest.raises(ValueError):
            admit()
        assert Handoff.read(tmp_path) == h
        assert not (tmp_path / (g.epoch + ".pending")).exists()
    else:
        admit()
        assert not (tmp_path / "pickup.hold").exists()
        assert (tmp_path / (g.epoch + ".previous-loss")).is_file()
        assert (tmp_path / (g.epoch + ".operator-motion")).is_file()
        with pytest.raises((FileExistsError, ValueError)):
            admit()
