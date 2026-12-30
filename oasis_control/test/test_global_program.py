# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Replay final registered exposures through the resident worker without ROS."""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import campaign
from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train import positioning
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.regulation import CIRCUIT

from .test_trajectory import make
from .test_trajectory import tick


@pytest.fixture
def installation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    (tmp_path / "equipment.json").write_text(
        json.dumps({"equipment": cruise.PROFILE["equipment"]})
    )
    monkeypatch.setattr(cruise, "check_files", Mock())
    return tmp_path


def profile(x: float = 1.0, travel: int = 0) -> Row:
    return {
        "seed": 12,
        "end": "coast",
        "entry": {
            "origin_mm": round(x * 1000),
            "travel_mm": travel,
            "speed_mm_s": 450 if travel else 0,
            "tolerance_mm_s": 120 if travel else 0,
            "half_mm": 250 if travel else 0,
            "cut": 0,
        },
        "steps": [
            {"op": "hold", "pwm": 63, "ms": 450},
            {"op": "hold", "pwm": 98, "ms": 550},
        ],
    }


def event(t: int, bit: int, x: float) -> str:
    return f"{t} {bit} {t} {t} {t} {t} 1 {x} .004 1 .013 1 0 0 0 0 0 0 0 0 0 0 0 .001 0 0 0 1 stripe {t} 0 0 0"


def sample(
    d: departure.Direct,
    t: int,
    x: float,
    bits: tuple[int, ...] = (2, 16),
    speed: float = 0.0,
) -> Row:
    d.single = True
    d.until = t + NS
    for bit in bits:
        d.receive(event(t, bit, x % CIRCUIT), t, t, b"publisher")
    return {
        "direct": d.snapshot(t),
        "fused": {
            "state": "recent",
            "observed_ns": t,
            "track_receipt_ns": t,
            "status_receipt_ns": t,
            "ns": t,
            "position_m": x % CIRCUIT,
            "velocity_mps": speed,
            "cameras": sum(bits) or 2,
            "covariance": [0.000225, 0, 0, 0.0009],
        },
        "tap_v": [0, 0],
        "volts": 0,
        "duty": 0,
    }


def begin(
    path: Path, x: float, travel: int = 0
) -> tuple[Operation, departure.Direct, int]:
    op: Operation = Operation(make(path, profile(x, travel)))
    d: departure.Direct = departure.Direct()
    for i in range(11):
        t: int = NS + i * 100_000_000
        row: Row = tick(op, t, **sample(d, t, x))
        assert "withdraw" not in row
    assert op.index == 1 and "global_origin" in row
    return op, d, t


def test_consecutive_starts(installation: Path) -> None:
    for x in (CIRCUIT - 0.02, 0.53):
        op, d, t = begin(installation, x)
        for j in range(1, 17):
            # Lose one view, then overlap the next camera during departure
            bits: tuple[int, ...] = (2,) if j <= 2 else (2, 4) if j <= 5 else (4,)
            at: int = t + j * 100_000_000
            result: Row = tick(op, at, **sample(d, at, x + j * 0.03, bits, 0.3))
            assert "withdraw" not in result
            if j == 3:
                assert "motion" in result and result["travel"]["rear_m"] > x
            if op.terminal:
                break
        assert op.terminal and op.coasting
        with pytest.raises(ValueError, match="Terminal"):
            tick(op, at + NS)


@pytest.mark.parametrize(
    "case", ["one", "miss", "changed", "conflicting", "provisional", "timing", "lost"]
)
def test_refuse_rest(case: str) -> None:
    d: departure.Direct = departure.Direct()
    for i in range(12):
        t: int = NS + i * 100_000_000
        r: Row = sample(d, t, 1.0, (2,) if case == "one" else (2, 4))
    if case == "changed":
        d.receive(event(t, 4, 1.0), t, 4, b"other")
    if case == "conflicting":
        d.receive(event(t, 4, 1.2), t, 4, b"publisher")
    if case == "provisional":
        d.receive("120 3000 event provisional", t, 4, b"publisher")
    if case == "miss":
        d.rows.clear()
    if case == "timing":
        t += 300_000_000
    if case == "lost":
        r["fused"] = {"lost": True}
    r["direct"] = d.snapshot(t)
    with pytest.raises(ValueError):
        departure.origin(r, t)


@pytest.mark.parametrize(
    "case", ["stop", "stationary", "no_feedback", "reversal", "expired", "direct_loss"]
)
def test_irreversible_interruption(installation: Path, case: str) -> None:
    op, d, t = begin(installation, 1.0)
    for j in range(1, 12):
        at: int = t + j * 100_000_000
        state: Row = sample(d, at, 1.0)
        if case == "stop":
            state["estop"] = True
        if case == "no_feedback":
            state["confirmed_ns"] = 0
        if case == "reversal":
            state["fused"]["velocity_mps"] = -0.25
        if case == "expired":
            state["phase"] = "idle"
        if case == "direct_loss":
            state["direct"] = {}
        row: Row = tick(op, at, **state)
        assert "motion" not in row
        if "withdraw" in row:
            break
    assert op.terminal and not op.coasting
    with pytest.raises(ValueError):
        tick(op, at + NS)


@pytest.mark.parametrize("case", ["excite", "miss", "cut"])
def test_position(
    installation: Path, case: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    x: float = CIRCUIT - 0.18
    op, d, t = begin(installation, x, 650)
    assert op.positioner
    if case == "cut":
        op.entry["cut"] = 1
    for j in range(1, 26):
        at: int = t + j * 100_000_000
        rear: float = x + j * 0.045
        state: Row = sample(d, at, rear, (2, 4), 0.45)
        state.update(timer=[at // NS, at % NS // 1000], volts=3.1, supply_v=12.0)
        monkeypatch.setattr(
            op.positioner,
            "update",
            Mock(
                return_value={
                    "valid": True,
                    "predicted": 0.2 if case == "miss" else 0.45,
                    "predicted_rear_m": (rear + 0.025) % CIRCUIT,
                    "prediction_covariance": [0.000225, 0, 0.0009],
                    "parameter_sigma_m_s": 0.002,
                    "confirmed_ns": op.changed + 1,
                    "application_ns": at + 53_000_000,
                    "proposed": 68,
                }
            ),
        )
        result: Row = tick(op, at, **state)
        assert "withdraw" not in result
        if result.get("gate", {}).get("action") in ("cut", "skip", "excite"):
            break
    assert result["gate"]["action"] == ("skip" if case == "miss" else case)
    assert op.coasting == (case != "excite")
    if case == "excite":
        assert op.index == 3 and result["requested"] == 63


def test_strict_wire(installation: Path) -> None:
    q: Row = profile(1, 700)
    assert positioning.decode(positioning.encode(q["entry"])) == q["entry"]
    with pytest.raises(ValueError):
        make(installation, {**q, "end": "park"})
    with pytest.raises(ValueError):
        make(installation, {**q, "entry": {**q["entry"], "speed_mm_s": 510}})
    assert make(installation, q)["drive"]["positioning"]
    assert departure.parse(event(NS, 1, -0.06), NS, 1)
    with pytest.raises(ValueError):
        departure.parse(event(NS, 2, -0.06), NS, 1)


def test_stop_and_nonce(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setenv("OASIS_TRAIN_CAMPAIGN_NONCE", "token")
    root: Path = tmp_path / ".local/state/oasis/train-console"
    root.mkdir(parents=True)
    state: Row = {
        "nonce": "token",
        "id": "test",
        "phase": "recording",
        "plan": {"digest": "hash"},
        "pid": os.getpid(),
        "stop_ns": 0,
        "expires": time.monotonic() + 10,
    }
    campaign.save(root / "campaign.json", state)
    attend.campaign_check("key", "hash", submit=True)
    with pytest.raises(FileExistsError):
        attend.campaign_check("key", "hash", submit=True)
    attend.campaign_check("key", "hash")
    (root / "campaign.stop").touch()
    with pytest.raises(RuntimeError):
        attend.campaign_check("key", "hash")


def breakaway() -> Row:
    return dict(profile(), breakaway=True, steps=[{"op": "hold", "pwm": 63, "ms": 400}])


def test_breakaway_key(installation: Path) -> None:
    spec: Row = breakaway()
    route: Row = make(installation, spec)
    key: str = route["operation"]
    assert key == "drive-102-0-0-p1-g03e8" + "0000" * 5 + "k0000000c013f019000"
    assert route["drive"]["breakaway"] is True
    assert route["route"] == [0, 63, 0]
    assert route["visits"] == [0, 1, 1, 1, 2]
    del spec["breakaway"]
    old: Row = make(installation, spec)
    assert old["operation"] == key.replace("k", "")
    assert "breakaway" not in old["drive"]
    assert cruise.digest(old) != cruise.digest(route)
    for bad in (
        key[:-4] + "01f400",
        key.replace("3f0190", "440190"),
        key + "3f019000",
        key.replace("g03e8" + "0000" * 5, ""),
    ):
        with pytest.raises(ValueError):
            cruise.program(installation, bad)
    for bad_profile in (
        dict(profile(travel=500), breakaway=True, steps=spec["steps"]),
        dict(profile(), breakaway=True),
        dict(spec, breakaway=1),
        dict(spec, breakaway=False),
        dict(breakaway(), end="park"),
        dict(breakaway(), steps=[{"op": "step", "pwm": 63, "ms": 400}]),
    ):
        with pytest.raises(ValueError):
            make(installation, bad_profile)


@pytest.mark.parametrize(
    "case",
    [
        "early",
        "late",
        "normal",
        "stalled",
        "restart",
        "loss",
        "estop",
        "no_timer",
        "slow_clock",
    ],
)
def test_breakaway(installation: Path, case: str) -> None:
    spec: Row = breakaway()
    if case == "normal":
        del spec["breakaway"]
    op: Operation = Operation(make(installation, spec))
    d: departure.Direct = departure.Direct()
    for i in range(11):
        t: int = NS + i * 100_000_000
        row: Row = tick(op, t, **sample(d, t, 1.0))
        assert "withdraw" not in row
    assert op.index == 1
    first: int = t + 90_000_000
    motion: int = 0
    for i in range(1, 12):
        now: int = t + i * 100_000_000
        j: int = 0 if case == "stalled" else max(0, i - 5) if case == "late" else i
        state: Row = sample(d, now, 1 + j * 0.03, speed=0.3 if j else 0.0)
        state["confirmed_ns"] = 0 if case == "no_timer" else first
        if i == 4:
            if case == "restart":
                state["confirmed_ns"] = first + 1
            if case == "loss":
                state["direct"] = {}
            if case == "estop":
                state["estop"] = True
        clock: int = t + NS + i * (75_000_000 if case == "slow_clock" else 100_000_000)
        row = tick(op, now, clock=clock, **state)
        if "motion" in row:
            motion = i
        if op.terminal:
            break
    assert op.terminal
    if case in ("stalled", "restart", "loss", "estop", "no_timer"):
        assert not op.coasting and row["withdraw"]
        return
    assert op.coasting and motion and row["index"] == 2
    if case == "normal":
        assert i == motion + 4
    else:
        assert i == max(motion, 7 if case == "slow_clock" else 5)
        assert row["breakaway"]["confirmed_ns"] == first
        assert row["breakaway"]["motion_ns"] == t + motion * 100_000_000
        assert row["breakaway"]["elapsed_ns"] >= 400_000_000
