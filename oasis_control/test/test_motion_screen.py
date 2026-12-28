# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Compare the admission screen with inert direction selection and T0 replay."""

from __future__ import annotations

import time

import pytest

from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import feasibility
from oasis_control.train import jog
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.experiment import Evidence
from oasis_control.train.track import JOINTS

from .test_fixed_departure import MS
from .test_fixed_departure import NS
from .test_fixed_departure import exposure
from .test_fixed_departure import frame
from .test_fixed_departure import state


POSE: float = 20.97854597604745


def test_operator_position() -> None:
    reverse: feasibility.Movement = feasibility.Movement("reverse")
    r: Row = reverse.station(POSE, 59, 150)
    assert r["status"] == "conditional"
    rear: float = r["rear_model_mm"]
    assert r["axle_model_mm"] == [rear, rear + 48, rear + 124, rear + 148]
    assert r["observation_mm"] == pytest.approx(84.021454)
    assert r["available_mm"] == pytest.approx(84.021454, abs=0.001)
    assert r["margin_mm"] == pytest.approx(20.597646, abs=0.002)
    assert r["limiting"] == "stripe coverage"
    assert r["measured_loaded_bound_mm"] is None
    assert r["nearest_conditional_mm"] == pytest.approx(POSE)
    short: Row = reverse.station(POSE, 59, 80)
    assert short["status"] == "uncommissioned" and short["powered_mm"] < r["powered_mm"]
    assert short["required_mm"] == pytest.approx(r["required_mm"])
    assert reverse.station(-15, 59, 150, 4)["status"] == "blocked"
    for x in (-30, 110):
        assert reverse.station(x, 59, 150)["status"] == "blocked"
    assert reverse.station(-15, 60, 150)["status"] == "uncommissioned"
    assert reverse.station(-15, 59, None)["status"] == "uncommissioned"


@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_field(direction: str, monkeypatch: pytest.MonkeyPatch) -> None:
    drive: Row = {"pwm": 59, "pulse_ms": 150, "direction": direction, "trial": True}
    t: int = 8 * NS
    monkeypatch.setattr(time, "monotonic_ns", lambda: t)
    counts: set[str] = set()
    for x in [POSE, *[i / 2 for i in range(-50, 211)]]:
        s: Row = {"view": frame(t, x), "observer": True, "camera_progress_ns": t}
        r: Row = feasibility.evaluate(s, drive, t)
        counts.add(r["status"])
        e: Evidence = Evidence(PROFILE["stops"], zero_ns=t, confirmed=t)
        g: jog.Interlock = jog.Interlock(drive, PROFILE["policy"], t - NS)
        g.stage = "rest"
        g.observe([frame(t - i * 80 * MS, x) for i in reversed(range(7))], t)
        if r["status"] == "conditional":
            assert g.prepare(e, s, t)
            assert (
                r["margin_mm"] >= 0
                and 0 <= r["swept_track_mm"][0] < r["swept_track_mm"][1] <= JOINTS[4]
            )
            assert r["nearest_conditional_mm"] == pytest.approx(x)
            g.stage = "ready"
            g.selected = t - 2
            g.verified = t - 1
            g.start_mono_ns = t - NS
            e.direction = g.sign
            with pytest.raises(ValueError):
                g.admit(
                    e, dict(s, view=frame(t, 0 if direction == "forward" else 95)), t
                )
            g.admit(e, s, t)
            assert g.issued == t
        else:
            with pytest.raises(ValueError):
                g.prepare(e, s, t)
    assert counts == {"conditional", "blocked"}
    assert feasibility.evaluate(s, drive, t + 201 * MS)["status"] == "blocked"


def feed(d: departure.Direct, t: int, x: float, v: float = 0) -> Row:
    d.receive(exposure(t, 2, x), t, t // MS, b"exact")
    return state(d, t, x, v)


@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_circuit(direction: str) -> None:
    move: feasibility.Movement = feasibility.Movement(direction)
    for joint, x0 in enumerate(JOINTS[:-1]):
        d: departure.Direct = departure.Direct()
        d.single = True
        d.until = 20 * NS
        t: int = NS
        x: float = x0 / 1000
        for _ in range(11):
            t += 100 * MS
            s: Row = feed(d, t, x)
        travel: departure.Travel = departure.Travel.from_rest(
            PROFILE["policy"], direction, s, t, NS
        )
        screen: Row = move.circuit(travel.start, 100)
        assert all(0 <= a < JOINTS[-1] for a in screen["axle_model_mm"])
        assert len(screen["axle_model_mm"]) == 4
        if 50 <= joint <= 56:
            assert screen["status"] == "blocked"
        assert screen["status"] in ("blocked", "uncommissioned")
        assert (
            feasibility.evaluate(s, {"direction": direction}, t)["status"]
            != "conditional"
        )
        after: int = t + 1
        # Test observations even in excluded segments. Nothing is dispatched.
        for _ in range(5):
            x += 0.025 * move.sign
            t += 100 * MS
            r: Row = travel.update(feed(d, t, x, 0.25 * move.sign), t, after, True)
        assert r["measured"][0]["displacement_m"] == pytest.approx(0.1 * move.sign)
        assert travel.rear == pytest.approx(x)
        zero: int = t + 1
        for _ in range(17):
            t += 100 * MS
            s = feed(d, t, x)
        stop: Row = travel.stopped(s, t, zero)
        assert stop["unwrapped_m"] == pytest.approx(x)
        # Next movement must requalify at fresh rest, even at the previous stop.
        other: str = "forward" if direction == "reverse" else "reverse"
        with pytest.raises(departure.Waiting):
            departure.Travel.from_rest(PROFILE["policy"], other, s, t, t, stop)
        nxt: departure.Travel = departure.Travel.from_rest(
            PROFILE["policy"], other, s, t, zero, stop
        )
        assert nxt.sign == -move.sign
        with pytest.raises(ValueError):
            departure.same_rest(stop, dict(stop, publisher="reconnected"))


def test_selection_elsewhere(monkeypatch: pytest.MonkeyPatch) -> None:
    t: int = NS
    monkeypatch.setattr(time, "monotonic_ns", lambda: t)
    g: jog.Interlock = jog.Interlock({"direction": "forward"}, PROFILE["policy"], t)
    d: departure.Direct = departure.Direct()
    d.single = True
    d.until = 10 * NS
    e: Evidence = Evidence(PROFILE["stops"], direction=-1)
    for _ in range(39):
        t += 100 * MS
        s: Row = feed(d, t, 4.1)
        s.update(observer=True, view=frame(t), camera_progress_ns=t)
        g.check_view(s, t)
        g.observe([s["view"]], t)
        e.confirmed = e.zero_ns = t
        if g.prepare(e, s, t):
            assert not g.selected and g.proof
            g.selected = t
            e.direction = 1
        if g.stage == "ready":
            g.admit(e, s, t)
            break
    assert g.issued and g.selected < g.verified < g.issued


def test_sweep_contains_couplers() -> None:
    """Keep the complete Motor 01 model inside each signed sweep."""
    from oasis_perception.train.model import boxcar

    xs: list[float] = [float(x) for face, _ in boxcar() for x in face[:, 0]]
    assert (min(xs), max(xs)) == pytest.approx((-34, 192))
    for direction in ("forward", "reverse"):
        move: feasibility.Movement = feasibility.Movement(direction)
        lo, hi = move.footprint(15, 100, 5)
        for rear in (15, 15 + move.sign * 100):
            assert lo < rear + min(xs) - 5
            assert hi > rear + max(xs) + 5
