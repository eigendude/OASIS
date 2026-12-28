# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Closed survey, load, renderer and controller consistency."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from oasis_control.measurement.support import Row
from oasis_control.train import home
from oasis_control.train import station_grade as g
from oasis_control.train.feasibility import Movement
from oasis_control.train.production import installed


ROOT: Path = Path(__file__).resolve().parents[2]


def test_station_grade() -> None:
    assert g.level_straight(1) == (0.0, 0.512)
    assert g.grade(76) == pytest.approx(0.0064 / (0.040 * math.pi))
    for j, h in enumerate(g.Z[:-1]):
        assert g.surface(g.S[j]) == pytest.approx((h, home.grade(j)))
    for j in [77, 0, 1, 2, 3]:
        assert g.Z[j] == pytest.approx(0.0192)
        assert g.grade(j) == 0
    assert g.geometry(0.2238817211533378)["gravity_m_s2"] == 0
    q: Row = g.geometry(0.48)
    assert q["grade"] == pytest.approx([0] + [g.grade(4)] * 3)
    assert q["gravity_m_s2"] == pytest.approx(
        -0.75 * g.G * math.sin(math.atan(g.grade(4)))
    )
    assert q["contact_pitch_rad"] != q["chord_pitch_rad"] < 0
    assert g.geometry(0.48, (1.0, 0.0, 0.0, 0.0))["gravity_m_s2"] == 0
    assert g.crossings(-0.15, 0.7) == g.crossings(0.7, -0.15)[::-1]
    assert len([e for e in g.crossings(-0.15, 0.01) if e["joint"] == 0]) == 4
    with pytest.raises(ValueError):
        g.geometry(math.nan)
    with pytest.raises(ValueError):
        g.geometry(0.2, (0.1,) * 4)


def test_load() -> None:
    from oasis_control.train.rail_load import Road
    from oasis_control.train.rail_load import four_contact

    road: Road = four_contact()
    assert installed()["tracks/current"]["data"]["track_sha256"] == g.SURVEY
    for s in road.knots:
        for x in (s - 1e-7, s, s + 1e-7, s - road.length_m):
            assert -g.G * road.at(x).slope == pytest.approx(
                g.geometry(x)["gravity_m_s2"]
            )


def test_native_parity() -> None:
    cv = pytest.importorskip("cv2")
    pytest.importorskip("oasis_perception")
    import numpy as np
    from oasis_perception.train.bridge import controller
    from oasis_perception.train.track import Track

    path: Path = ROOT / "oasis_perception_py/config/track.npz"
    if not (ROOT / "oasis_visualization/config/train.yml.gz").exists():
        pytest.skip("Source-only native asset")
    assert (
        controller(path)
        == (ROOT / "oasis_control/oasis_control/train/rail.json").read_bytes()
    )
    track: Track = Track(path)
    scene = cv.FileStorage(str(ROOT / "oasis_visualization/config/train.yml.gz"), 0)
    assert scene.getNode("track_sha256").string() == g.SURVEY
    np.testing.assert_allclose(
        scene.getNode("rails").mat(),
        np.c_[
            track.along * 0.001,
            track.joints * 0.001,
            track.plan_derivative,
            track.bank,
            track.turn,
        ],
        atol=1e-14,
    )
    np.testing.assert_allclose(
        scene.getNode("contact_residual").mat(), track.contact_residual * 0.001
    )
    scene.release()
    for x in np.linspace(-300.0, 800.0, 301):
        np.testing.assert_allclose(
            g.contact(x / 1000), track.pose(x)[:3, 3] / 1000, atol=1e-12
        )
        assert g.geometry(x / 1000)["chord_pitch_rad"] == pytest.approx(
            math.asin(track.pose(x)[2, 0]), abs=1e-11
        )


def test_stripe_sweep() -> None:
    for n in range(-250, 1051):
        x: float = n / 10
        for d in ("forward", "reverse"):
            r: Row = Movement(d).station(x, 59, 150)
            for k in ("rear_model_mm", "alternative_projection_mm"):
                assert len(g.geometry(r[k] / 1000)["grade"]) == 4
            assert Movement(d).station(x, 59, 75)["required_mm"] == pytest.approx(
                r["required_mm"]
            )


def test_obsolete_registration_cannot_create_a_position() -> None:
    from oasis_control.nodes.station_capture import PANEL_SURVEY
    from oasis_control.nodes.station_capture import registered_value

    raw: list = [20.0, False, 456]
    value, info = registered_value(raw, g.SURVEY)
    assert value == [None, False, None] and not info["registration_valid"]
    assert info["legacy_rear_m"] == 0.020 and info["legacy_exit_px"] == 456
    assert registered_value(raw, PANEL_SURVEY)[0] == raw
    assert registered_value([None, None, None], g.SURVEY)[0] == [None, None, None]
