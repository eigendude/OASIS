################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from oasis_control.cli.motor01_cli import readiness
from oasis_control.train.commission import configure
from oasis_control.train.qualification import qualify
from oasis_control.train.simulate import Plant

from .test_motor01 import setup_check


def fixture(root: Path, motor: str) -> None:
    common: dict[str, Any] = {
        "equipment": "fixture",
        "evidence": "synthetic",
        "max_volts": 3.7,
        "max_amps": 0.35,
        "valid_until": 4000000000.0,
    }
    station: dict[str, Any] = dict(
        common,
        loss_seconds=0.55,
        **dict.fromkeys(
            (
                "rail",
                "feeders",
                "cutoff",
                "supply",
                "takeover",
                "containment",
                "relative_position",
            ),
            "test",
        ),
    )
    (root / "equipment.json").write_text(json.dumps(station))
    (root / motor).mkdir()
    limits: dict[str, Any] = dict(
        common,
        motor=motor,
        conditions="test",
        seconds=500,
        max_a2_s=16,
        exposure=10,
        cooling=100,
    )
    (root / motor / "limits.json").write_text(json.dumps(limits))


def test_nine_independent_starts(tmp_path: Path) -> None:
    for n in range(1, 10):
        motor: str = f"{n:02d}"
        fixture(tmp_path, motor)
        request: dict[str, Any] = {
            "motor": motor,
            "mode": "check",
            "conditions": "test",
            "evidence": "protected bench",
            "valid_until": 500,
            "counts": [46],
            "start": 46,
            "seconds": 4,
        }
        data, debit = qualify(tmp_path, motor, request, 1, 100)
        r = configure(data, True, motor=motor)
        assert r.motion.limits.suspect_a is None and r.reserve == 0.55
        assert not debit.path.exists()
        debit.save()
        p = Plant()
        for k in range(50):
            i = p.advance(k * 0.05)
            p.write(i.now, r.control.tick(i).pwm)
        assert p.count == 46 and p.distance > -50
        # A fresh process after owner loss sees the same full reservation
        _, again = qualify(tmp_path, motor, request, 10, 110)
        assert again.record["seconds"] == 8
        again.save()
        with pytest.raises(ValueError, match="remaining exposure"):
            qualify(tmp_path, motor, request, 20, 120)
        _, cooled = qualify(tmp_path, motor, request, 114, 214)
        assert cooled.record["seconds"] == 4
        with pytest.raises(ValueError, match="expired"):
            qualify(tmp_path, motor, request, 115, 498)
        with pytest.raises(ValueError):
            qualify(tmp_path, motor, dict(request, conditions="other"), 115, 215)
        with pytest.raises(ValueError):
            qualify(tmp_path, motor, dict(request, max_amps=0.36), 115, 215)
        with pytest.raises(ValueError):
            configure(dict(data, seconds=10), True, motor=motor)
        debit.path.write_text("truncated")
        with pytest.raises(ValueError):
            qualify(tmp_path, motor, request, 150, 250)


def test_query_never_clears(tmp_path: Path) -> None:
    fixture(tmp_path, "01")
    (tmp_path / "01/check.json").write_text(json.dumps(setup_check()))

    def send(msg: dict[str, Any]) -> dict[str, Any]:
        assert msg["action"] == "preview" and "clear" not in msg
        return {"error": "", "admission_issues": ["request lacks current clearance"]}

    result = readiness(tmp_path, "01", send)
    assert result["eligible_with_fresh_clearance"] == ["check"]
    assert result["blocked_by"]["pair"]


def test_study_requires_station_survey(tmp_path: Path) -> None:
    fixture(tmp_path, "01")
    file = tmp_path / "equipment.json"
    station = json.loads(file.read_text())
    station.pop("relative_position")
    file.write_text(json.dumps(station))
    data = setup_check()
    data.update(evidence="fixture", conditions="test", valid_until=4e9)
    qualify(tmp_path, "01", data, 0, 1)
    data["mode"] = "study"
    with pytest.raises(ValueError, match="relative_position"):
        qualify(tmp_path, "01", data, 0, 1)


def test_unknown_cooling_never_restores_exposure(tmp_path: Path) -> None:
    fixture(tmp_path, "01")
    path = tmp_path / "01/limits.json"
    limits = json.loads(path.read_text())
    limits.pop("cooling")
    path.write_text(json.dumps(limits))
    data = setup_check()
    data.update(
        conditions="test", evidence="bench", valid_until=4e9, seconds=4, exposure=4
    )
    for t in (1, 10000):
        _, debit = qualify(tmp_path, "01", data, t, t)
        debit.save()
    with pytest.raises(ValueError, match="remaining exposure"):
        qualify(tmp_path, "01", data, 20000, 20000)


def test_only_use_the_requested_motion_calibration(tmp_path: Path) -> None:
    fixture(tmp_path, "01")
    path = tmp_path / "equipment.json"
    equipment = json.loads(path.read_text())
    equipment.pop("relative_position")
    path.write_text(json.dumps(equipment))
    data = setup_check()
    data.update(
        mode="motion",
        circuit={},
        conditions="test",
        evidence="bench",
        valid_until=4e9,
        seconds=4,
        exposure=4,
    )
    data.pop("suspect_a")
    profile, _ = qualify(tmp_path, "01", data, 1, 1, operation="drive")
    configure(profile, False, mode="drive", amount=1)
    with pytest.raises(ValueError):
        configure(dict(profile, exposure=3.5), False, mode="drive", amount=1)
    with pytest.raises(ValueError, match="relative_position"):
        qualify(tmp_path, "01", data, 1, 1, operation="lap")


def test_attended_preview_is_scoped_to_one_duration(tmp_path: Path) -> None:
    fixture(tmp_path, "09")
    (tmp_path / "09/check.json").write_text(json.dumps(dict(setup_check(), motor="09")))

    def send(msg: dict[str, Any]) -> dict[str, Any]:
        assert msg["mode"] == "check" and msg["action"] == "preview"
        assert msg["motor"] == "09" and msg["amount"] == 0.3
        assert msg["supervised"] and "clear" not in msg
        return {"error": "", "admission_issues": ["need manual_cutoff evidence"]}

    result: dict[str, Any] = readiness(
        tmp_path, "09", send, seconds=0.3, supervised=True
    )
    assert result["blocked_by"] == {"check": ["need manual_cutoff evidence"]}
    assert not result["eligible_with_fresh_clearance"]
    assert not (tmp_path / "09/exposure.json").exists()


def test_timed_start_covers_stationary_loss_tail() -> None:
    data: dict[str, Any] = dict(setup_check(), breakaway=0.3, exposure=1, reserve=0.7)
    with pytest.raises(ValueError, match="stationary"):
        configure(data, True, amount=0.3)
    configure(data, True, amount=0.2)
