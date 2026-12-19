################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Production commissioning inputs, measured output and one-attempt limits."""

from __future__ import annotations

import time
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.nodes.motor01 import StationRun
from oasis_control.train.commission import BLOCK
from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.commission import Run
from oasis_control.train.commission import configure
from oasis_control.train.commission import pin_count
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.motor import MotorAdapter
from oasis_control.train.simulate import Plant

from .test_station_manager import _make_pwm_station_manager


def setup_check() -> dict[str, Any]:
    return {
        "mode": "check",
        "motor": "01",
        "conditions": "test",
        "evidence": "synthetic",
        "valid_until": 4e9,
        "start": 57,
        "counts": [57],
        "max_volts": 3.7,
        "max_amps": 0.35,
        "suspect_a": 0.16,
        "seconds": 60,
        "max_a2_s": 2,
        "exposure": 6.2,
        "breakaway": 3.1,
    }


def test_one_count_has_no_implicit_ladder() -> None:
    data: dict[str, Any] = setup_check()
    for key, value in (
        ("start", 59),
        ("mode", "study"),
        ("max_amps", float("nan")),
        ("counts", [57, 59]),
        ("seconds", 0.2),
        ("max_a2_s", 0),
    ):
        with pytest.raises(ValueError):
            configure({**data, key: value}, True)
    with pytest.raises(ValueError):
        configure(data, False)


@pytest.mark.parametrize("n", [38, 53, 55, 57, 59, 64, 68])
def test_pin_sample_needs_consistent_complete_cycles(n: int) -> None:
    high: int = (n + 1) * 16
    period: bytes = bytes([2]) * high + bytes(4096 - high)
    wave: bytes = (period * 10)[320 : BLOCK + 320]
    assert pin_count(wave) == n
    assert pin_count(bytes(BLOCK)) == 0
    for broken in (
        wave[1:],
        bytes([1]) * BLOCK,
        bytes([2]) * BLOCK,
        wave[:8192] + bytes(BLOCK - 8192),
        wave[:8192] + bytes([2]) * 16 + wave[8192:-16],
    ):
        with pytest.raises(ValueError):
            pin_count(broken)


@pytest.mark.parametrize("fault", ["", "stall", "pickup", "feedback"])
def test_bounded_check_never_retries(
    monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    run: Run = configure(setup_check(), True)
    manager, pwm, _ = _make_pwm_station_manager()
    writer: MotorAdapter = MotorAdapter(manager, run.control, run.counts)
    now: float = 0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    plant: Plant = Plant()
    launched: bool = False
    for n in range(1200):
        now = n * 0.05
        d: Decision = writer.tick(plant.advance(now, fault if launched else ""))
        plant.write(now, d.pwm)
        launched |= bool(d.pwm)
        if d.phase == "hold":
            break
    assert launched and d.phase == "hold" and not d.pwm
    if not fault:
        assert d.reason == "observed return"
    elif fault == "feedback":
        assert d.reason == "feedback"
    else:
        assert d.reason == ("loaded start" if fault == "stall" else "pickup suspect")
    assert pwm.messages[-1].duty_cycle == 0


def setup_study() -> dict[str, Any]:
    data: dict[str, Any] = setup_check()
    data.update(
        mode="study",
        counts=[55, 57, 59, 64, 68],
        loaded=59,
        acceleration=0.5,
        drift=0.25,
        retry_budget=2.0,
        speeds={"55": 140, "57": 150, "59": 160, "64": 190, "68": 230},
        ladder=[[n, 25, 49, 0.29] for n in [55, 59, 64, 68]],
        parking={
            "brake": 0.12,
            "coast_spread": 0.04,
            "return_drive": False,
            "crawl": 55,
            "approach": 55,
            "goal": 50,
            "tolerance": 15,
            "verify": 8,
            "approach_budget": 80,
        },
    )
    return data


def test_study_requires_all_measured_settings() -> None:
    data: dict[str, Any] = setup_study()
    run: Run = configure(data, False)
    assert isinstance(run.control, Controller)
    assert run.control.passages.plane == STATION_PLANE
    # A first pair at 59 must not require prior qualification at 64 or 68
    short: Run = configure({**data, "ladder": data["ladder"][:2]}, False)
    assert isinstance(short.control, Controller)
    assert short.control.study.target.pwm == 59
    del data["speeds"]["68"]
    with pytest.raises(ValueError):
        configure(data, False)


def test_lower_count_only_after_confirmed_motion(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    data: dict[str, Any] = setup_check()
    with pytest.raises(ValueError):
        configure({**data, "roll": 59, "counts": [57, 59]}, True)
    run: Run = configure({**data, "roll": 55, "counts": [55, 57]}, True)
    manager, _, _ = _make_pwm_station_manager()
    writer: MotorAdapter = MotorAdapter(manager, run.control, run.counts)
    now: float = 0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    plant: Plant = Plant()
    counts: list[int] = []
    for k in range(1200):
        now = k * 0.05
        d: Decision = writer.tick(plant.advance(now))
        plant.write(now, d.pwm)
        if not counts or d.pwm != counts[-1]:
            counts.append(d.pwm)
        if d.pwm == 55:
            assert run.motion.departed
        if d.phase == "hold":
            break
    assert counts == [0, 57, 55, 0]
    assert d.reason == "observed return"


def test_pin_block_arriving_during_feedback(monkeypatch: pytest.MonkeyPatch) -> None:
    session: StationRun = StationRun.__new__(StationRun)
    session.run = None
    session.pending = None
    session.pin_time = 1.0
    session.count = 57
    session.fault = ""
    now: float = 1.08
    monkeypatch.setattr(time, "monotonic", lambda: now)
    raw: bytes = (1_070_000_000).to_bytes(8, "little") + bytes(BLOCK)
    target: Mock = Mock()
    target.recv.side_effect = [raw, BlockingIOError, raw, BlockingIOError]
    session.pins = target
    session.read_pins(1.05)
    assert session.count == 57 and not session.fault
    session.read_pins(1.08)
    assert session.count == 0 and session.pin_time == 1.07
    session.read_pins(1.08)
    assert session.count is None and session.pin_quality == "pin timestamp"
    assert not session.fault
