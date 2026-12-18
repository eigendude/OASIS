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
from oasis_control.train.falcon import FalconArcReturn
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
    assert not check(c, "vision", voltage=2.7)
    assert "bend" in check(Coverage(), "vision", voltage=2.785, exit_age=3_600_000_000)
    assert (
        check(Coverage(), "vision", voltage=2.8)
        == "fresh_landmark_or_feedback_required"
    )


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


def arc(i: int, x: int) -> tuple[str, int, int]:
    stamp = NOW + i * 66_666_667
    return (
        json.dumps(
            {
                "stamp_ns": stamp,
                "source": "falcon",
                "landmark": "station-curve",
                "arc": [x, 0.98, 0.96, 0.76, 3900],
                "fingerprint": i + 80,
                "outbound": 0,
                "tag": 0,
            }
        ),
        stamp,
        stamp + 160_000_000,
    )


@pytest.mark.parametrize("moving", [False, True])
def test_registered_alternate_does_not_score_or_hide_stall(moving: bool) -> None:
    c = Coverage()
    for i in [0, 1, 2, 3, 4, 2, 0]:
        raw, stamp, now = arc(i, 18 + i if moving else 18)
        c.optical("writer", raw, stamp, now, now, NOW - 22_000_000_000)
    assert c.arc_stamp == arc(4, 22)[1]
    assert c.turn_covered(4, 2.785, arc(4, 22)[2]) == moving
    assert not c.turn_covered(4, 2.785, c.arc_stamp + FRESH_NS)
    assert not c.turn_covered(3, 2.785, arc(4, 22)[2])


def test_falcon_arc_coast_and_relaunch() -> None:
    for seat in (*range(24, 49), 56):
        _arc_relaunch(seat)
    assert 49 not in FalconArcReturn.seats


def _arc_relaunch(seat: int) -> None:
    p = FalconArcReturn("station", "writer")
    p.view.recording = True
    p.view.until = NOW + FRESH_NS

    def see(i: int, x: int) -> str:
        data, s, t = arc(i, x)
        return p.wall_frame("writer", data, s, t, t)

    for i in range(-35, 1):
        assert not see(i, seat)
    p.view.recording = False
    assert p.rest_ready(NOW + 165_000_000)
    assert p.launch(NOW + 165_000_000) == "wall_rest_unverified"
    p.view.recording = True
    assert not p.launch(NOW + 165_000_000)
    assert p.target == 2.2
    p.active = True
    for i in range(1, 6):
        assert not see(i, seat + i)
    assert p._launch_progress()
    assert not see(2, 1)
    assert p.current == seat + 5
    assert see(6, seat + 16) == "unexpected_motion"


def test_arc_missing_mask_cannot_refresh_or_vote() -> None:
    p = FalconArcReturn("station", "writer")
    p.active = True
    p.launched = NOW
    p.current = 53
    p.camera = "falcon"
    p.fresh_until = NOW + FRESH_NS
    data, s, t = arc(1, 54)
    m = json.loads(data)
    m["arc"][2] = 0.886
    assert not p.wall_frame("writer", json.dumps(m), s, t, t)
    assert p.current == 53 and p.fresh_until == NOW + FRESH_NS and p.advances == 0
    assert (
        p.wall_frame("writer", json.dumps(m), s, t, NOW + FRESH_NS + p.overlap_ns)
        == "curve_overlap_exhausted"
    )
    m["arc"][0] = 67
    assert (
        p.wall_frame("writer", json.dumps(m), s, t, t) == "falcon_landmark_unverified"
    )


def test_weak_rest_match_requires_full_remaining_rest_proof() -> None:
    for count in (2, 4):
        p = FalconArcReturn("station", "writer")
        p.view.recording = True
        p.view.until = NOW + FRESH_NS
        for i in range(-34, 1):
            data, s, _ = arc(i, 56)
            t = s + 80_000_000
            missing = -14 <= i < -14 + count
            if missing:
                m = json.loads(data)
                m["arc"][2] = 0.89
                data = json.dumps(m)
            previous = p.stamp
            assert not p.wall_frame("writer", data, s, t, t)
            if missing:
                assert p.stamp == previous
        assert p.rest_ready(NOW + 100_000_000) == (count == 2)
        assert not p.rest_ready(NOW + FRESH_NS)
        assert p.launch(NOW + 100_000_000) == (
            "" if count == 2 else "wall_rest_unverified"
        )


def test_return_panel_is_specific_to_recovery_and_transfers_before_limit() -> None:
    from oasis_control.train.coverage import arc_index

    plan = FalconArcReturn("station", "writer")
    plan.view.recording = True
    plan.view.until = NOW + FRESH_NS
    for i in range(-35, 5):
        x = 64 + max(0, i)
        data, stamp, now = arc(i, x)
        m = json.loads(data)
        m["arc"] = [x, 0.97, 0.79, 0.59, 1150]
        m["arc_body"] = [x, 0.92, 0.53, (664, 644, 611, 580, 550)[x - 64]]
        with pytest.raises(ValueError):
            arc_index(m)
        for bad in ([63, 0.92, 0.53, 700], [x, 0.89, 0.5, 650], [x, 0.96, 0.53, 80]):
            with pytest.raises(ValueError):
                arc_index(dict(m, arc_body=bad), returning=True)
        assert not plan.wall_frame("writer", json.dumps(m), stamp, now, now)
        if i == 0:
            assert plan.rest_ready(NOW + 165_000_000)
            assert not plan.launch(NOW + 165_000_000)
            plan.active = True
    assert plan.current == 68 and plan._launch_progress()
    assert not plan.count
    assert 63 not in plan.seats and 65 not in plan.seats


def test_calibrated_front_start_requires_second_view() -> None:
    from oasis_control.train.falcon import FrontReturn

    p = FrontReturn("station", "writer")
    p.view.recording = True
    p.view.away = True

    p.view.until = NOW + FRESH_NS
    for i in range(-38, 1):
        data, stamp, now = arc(i, 69 + i % 2)
        p.view.stamp = stamp
        assert not p.view._point(
            {
                "rail_version": 1,
                "flow_from_ns": 0,
                "front_x": 505,
                "front_mm": 80.575,
                "x": None,
                "mm": None,
            },
            False,
        )
        m = json.loads(data)
        m["arc_body"] = [70, 0.87, 0.60, 530]
        m["front_match"] = 0.95
        assert not p.wall_frame("writer", json.dumps(m), stamp, now, now)
    assert p.panel_stamp == p.stamp == NOW
    p.view.mm = 82.1
    assert p.launch(now) == "initial_rest_unverified"
    p.view.mm = 80.575
    p.panel_stamp = 0
    assert p.launch(now) == "initial_rest_unverified"
    p.panel_stamp = p.stamp
    assert not p.launch(now)
    assert p.anchor == 505 and not p.count


def test_clipped_falcon_never_renews_or_overrules_station_rest() -> None:
    from oasis_control.train.falcon import FrontReturn

    p = FrontReturn("station", "writer")
    p.view.away = True
    for i in range(-75, 2):
        data, stamp, now = arc(i, 72)
        p.view.stamp = stamp
        p.view.until = now + FRESH_NS
        assert not p.view._point(
            {
                "rail_version": 1,
                "flow_from_ns": 0,
                "front_x": 460,
                "front_mm": 62.1,
                "x": None,
                "mm": None,
            },
            False,
        )
        m = json.loads(data)
        if i % 3:
            m["arc"] = [72, 0.99, 0.86, 0.76, 1173]
        assert not p.wall_frame("writer", json.dumps(m), stamp, now, now)
    assert p.stamp == NOW and p.rest_ready(now)
    assert not p.rest_ready(NOW + FRESH_NS)
    p.view.until = now
    assert not p.rest_ready(now)
    data, stamp, now = arc(2, 72)
    m = json.loads(data)
    m["arc"] = [72, 0.99, 0.86, 0.85, 1173]
    assert not p.wall_frame("writer", json.dumps(m), stamp, now, now)
    assert not p.window
