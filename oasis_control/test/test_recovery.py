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

import time
from pathlib import Path
from typing import Any

import pytest

from oasis_control.train import topics
from oasis_control.train.grant import Grant
from oasis_control.train.grant import issue
from oasis_control.train.grant import issue_lap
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

    for invalid in [frames(80.0), frames(74.0), frames(52.0)[:-12], frames(52.0)[::2]]:
        with pytest.raises(ValueError):
            issue_lap(tmp_path, g, 20, experiment="flying", reseated=invalid)
    assert (tmp_path / "pickup.hold").exists()
    expired = Grant("7" * 32, 90, "live", "3" * 32, "4" * 32, "5" * 32, "covered", True)
    with pytest.raises(ValueError):
        issue_lap(tmp_path, expired, 91, experiment="flying", reseated=frames(52.0))
    assert Handoff.read(tmp_path) == h
    issue_lap(tmp_path, g, 20, experiment="flying", reseated=frames(52.0))
    assert not (tmp_path / "pickup.hold").exists()
    assert (tmp_path / (g.epoch + ".reseat")).read_text() == "52.0"
    assert (tmp_path / (g.epoch + ".pending")).read_text() == g.line
