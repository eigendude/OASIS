# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train.load import Consist
from oasis_control.train.load import MotionFix
from oasis_control.train.load import Passage
from oasis_control.train.load import Reference
from oasis_control.train.load import motion_context
from oasis_control.train.load import reference
from oasis_control.train.withdrawal import failure_lines


def test_train_and_session_support() -> None:
    train: Consist = Consist(("02", "09"), "heavy", 16, "ballast", "a")
    q: Passage = Passage(
        1, train, 106, 32, 3.125, 0.01, 0.5, 0.1, (0.1, 0.15, 0.7), IRMS
    )

    def compare(p: Passage) -> Reference | None:
        return reference(
            p,
            [
                q,
                replace(q, session=2),
                replace(q, session=2),
                replace(q, session=3, load=(0.2, 0.05, 0.8)),
            ],
            speed_radius_m_s=0.03,
            acceleration_radius_m_s2=0.1,
        )

    result: Reference | None = compare(q)
    assert (
        result and result.sessions == (2, 3) and result.mean[0] == pytest.approx(0.15)
    )
    assert result.covariance[0][1] == pytest.approx(-0.005)
    assert result.covariance[0][2] == pytest.approx(0.005)
    assert result.covariance[2][2] == pytest.approx(0.005)
    for other in (
        replace(q, irms="unknown"),
        replace(q, pwm=-106),
        replace(q, velocity_m_s=0.7),
        replace(q, section=34),
        replace(q, train=replace(train, motors=())),
        replace(q, train=replace(train, motors=("02",))),
        replace(q, train=replace(train, wagons=15)),
        replace(q, grade=0.02),
    ):
        assert compare(other) is None


def test_progress_support() -> None:
    a: MotionFix = MotionFix(10, 11, 1, 0.001, 0.001, 0.002, "body", True)
    b: MotionFix = replace(a, observed_ns=20, delivered_ns=21)

    def decide(f: MotionFix, power: float = 0.4) -> str:
        return motion_context(
            [a, f],
            now_ns=22,
            max_gap_ns=10,
            span_ns=10,
            still_m=0.004,
            slow_m_s=0.01,
            signed_w=power,
            power_allowance_w=0.15,
        )

    assert decide(b) == "loaded without progress"
    assert decide(b, -0.3) == "possible pickup loss"
    assert decide(b, 0) == "stationary, load unresolved"
    assert decide(replace(b, position_m=1.1, speed_m_s=0.3)) == "body moving"
    for bad in (
        a,
        replace(b, identity=""),
        replace(b, identity="other"),
        replace(b, direct=False),
        replace(b, delivered_ns=25),
        replace(b, observed_ns=21),
        replace(b, position_allowance_m=0.01),
    ):
        assert decide(bad) == "unknown"


@pytest.mark.parametrize("power", [False, True])
def test_triggering_reply(tmp_path: Path, power: bool) -> None:
    policy: Row = {
        "power_s": 1,
        "support_s": 0.9,
        "current_pairs": 15,
        "irms": IRMS,
        "sum_a": 0.175,
        "sum_w": -0.15,
    }
    key: Row = {"resident": "a" * 32, "session": 1, "digest": "b" * 64}
    reason: str = "Sustained signed power" if power else "Sustained current"
    cut: int = 2_000_000_000
    owner: Row = {
        "reason": reason,
        "stop_ns": cut,
        "zero_ns": cut + 100000000,
        "protected": True,
    }
    ticket: Row = dict(**key, closed_ns=cut + 200_000_000, owner=owner)
    header: Row = {"request": key, "plan": {"request": {"policy": policy}}}
    count: int = 28 if power else 15
    raw: list[Row] = [
        {
            "ns": cut - 50000000 - (count - i - 1) * 34000000,
            "kind": "raw",
            "irms": IRMS,
            "values": [
                6,
                6,
                0.0625,
                0.05 if power else 0.115,
                0,
                -0.2 if power else 0.4,
            ],
        }
        for i in range(count)
    ]
    prior: Row = {
        "seq": 0,
        "measurements": {"irms": IRMS, "rows": raw, "overflow": False},
    }
    queued: Row = dict(raw[-1], ns=cut - 5000000, values=[0] * 6)
    final: Row = {
        "seq": 1,
        "event": {"withdraw": reason, "decision_ns": cut - 10000000},
        "measurements": {
            "irms": IRMS,
            "rows": [queued, dict(queued, ns=cut + 1)],
            "overflow": False,
        },
        "result": dict(phase="idle", **key, **owner),
    }
    folder: Path = tmp_path / "1"
    folder.mkdir()
    path: Path = folder / "owner.jsonl"
    path.write_text("".join(json.dumps(x) + "\n" for x in [header, prior, final]))
    lines: list[str] = failure_lines(tmp_path, ticket)
    assert f"Trigger · {count} pairs" in lines[0] and "1950000000" in lines[0]
    assert ("-0.200 W" if power else "177.500 mA") in lines[0]
    assert "After cut · 1 pair" in lines[-1]
    assert not failure_lines(tmp_path, dict(ticket, closed_ns=0))
    assert "unavailable" in failure_lines(tmp_path, dict(ticket, resident="other"))[0]
    prior["seq"] = 2
    path.write_text("".join(json.dumps(x) + "\n" for x in [header, prior, final]))
    assert "unavailable" in failure_lines(tmp_path, ticket)[0]
