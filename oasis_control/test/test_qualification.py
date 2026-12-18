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
