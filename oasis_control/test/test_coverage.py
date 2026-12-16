################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fault injection at a registered steady-cruise decision."""

from __future__ import annotations

import json

import pytest

from oasis_control.train import topics
from oasis_control.train.coverage import Coverage
from oasis_control.train.falcon import FalconReturn
from oasis_control.train.placement import FRESH_NS


NOW = 8_000_000_000


def check(
    c: Coverage,
    key: str,
    elapsed: int = 0,
    voltage: float = 2.55,
    exit_age: int = 1_000_000_000,
) -> str:
    return c.check(
        NOW + elapsed,
        lost={key: NOW + elapsed},
        steady=True,
        exit_ns=NOW - exit_age,
        stage=1,
        voltage=voltage,
        duty=0.052,
        electrical=True,
        output=True,
        idle=False,
    )


@pytest.mark.parametrize("gap", ["vision", topics.ADC, *topics.METERS, "pair"])
def test_common_budget(gap: str) -> None:
    c = Coverage(fallback_until=NOW + FRESH_NS)
    assert not check(c, gap)
    assert not check(c, topics.ADC, 90_000_000)
    assert check(c, "vision", 100_000_000) == "vision_recovery_timeout"


def test_clearance_and_speed() -> None:
    c = Coverage()
    assert check(c, topics.METERS[0]) == "unpaired_meters_without_registered_progress"
    assert "bend" in check(c, "vision", exit_age=4_300_000_000)
    assert check(c, "vision", voltage=2.7) == "fresh_landmark_or_feedback_required"


def test_curve_from_registered_rest() -> None:
    p = FalconReturn("station", "falcon")
    p.view.until = NOW + FRESH_NS
    p.view.recording = True

    def observe(i: int, y: int) -> str:
        stamp = NOW + i * 66_666_667
        frame = {
            "source": "image",
            "stamp_ns": stamp,
            "landmark": "station-curve",
            "tag": 0.98,
            "match": 0.95,
            "fingerprint": 100 + i,
            "end": y,
            "x": 356,
            "y": 249,
            "pixels": 867,
        }
        return p.wall_frame(
            "falcon", json.dumps(frame), stamp, stamp + 150_000_000, stamp + 150_000_000
        )

    for i in range(-31, 1):
        assert not observe(i, 311)
    assert not p.launch(NOW + 160_000_000)
    assert p.target == 2.2
    p.active = True
    p.high_water = 1
    p.advances = 1
    p.route.scan = (NOW, 0.188, 0.112)
    p.view.away = True
    p.began = p.launched = NOW - 2_100_000_000
    s = {
        "requested_voltage": 2.2,
        "limited_voltage": 2.2,
        "ramped_voltage": 2.0,
        "measured_voltage": 1.7,
        "duty_cycle": 0.041054,
    }
    assert not p.observe(s, True, NOW, NOW, NOW)
    assert p.target == 2.95
    assert not observe(1, 309)
    assert not observe(2, 307)
    assert p._launch_progress()
    previous = p.stamp, p.fresh_until, p.high_water
    assert not observe(2, 307)
    assert not observe(1, 299)
    assert previous == (p.stamp, p.fresh_until, p.high_water)


def test_apex_and_reordered_turn() -> None:
    c = Coverage()
    for i in range(5):
        stamp = NOW - (4 - i) * 66_666_667
        data = json.dumps(
            {
                "stamp_ns": stamp,
                "fingerprint": i,
                "tag": 0.93,
                "landmark": "return-bend",
                "apex": [1518 + i, 567 - i, 55, 50, 980],
            }
        )
        c.hallway("h", data, stamp, stamp, stamp)
    assert c.turn_covered(3, 2.785, NOW)
    c.hallway("h", json.dumps({"stamp_ns": NOW - 180000000}), NOW, NOW, NOW)
    assert c.turn_covered(3, 2.785, NOW)
    assert not c.turn_covered(3, 2.8, NOW)
    assert not c.turn_covered(4, 2.785, NOW)
    assert not c.turn_covered(3, 2.785, NOW + FRESH_NS)
