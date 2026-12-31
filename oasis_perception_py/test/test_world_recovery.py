################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exposure-time recovery tests for the real fusion and window interfaces."""

from __future__ import annotations

import itertools
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.world.evidence import Evidence
from oasis_perception.world.factors import Estimate
from oasis_perception.world.fusion import Fusion
from oasis_perception.world.runtime import authority
from oasis_perception.world.smoothing import fit
from oasis_perception.world.survey import load
from oasis_perception.world.travel import Policy
from oasis_perception.world.travel import Window
from test_world_flow import NS
from test_world_flow import POLICY
from test_world_flow import anchor
from test_world_flow import pair
from test_world_flow import stamp
from test_world_flow import window


@pytest.fixture(scope="module")
def runtime(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Evidence]:
    file = (
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    with authority(tmp_path_factory.mktemp("world") / "world.db", load(file)) as owner:
        yield Evidence(owner, NS - 1)


def tracker(runtime: Evidence, policy: Policy = POLICY) -> Fusion:
    f = runtime.fusion(policy, "boxcar/cw/0", Estimate(np.array([0.16])))
    for name, view in (("station", 1), ("hallway", 2)):
        f.bind(
            name,
            "E",
            survey=runtime.owner.survey,
            confirmed_ns=NS,
            until_ns=9 * NS,
            now=NS,
            view=view,
        )
    return f


@pytest.mark.parametrize("case", ["lag", "cap", "withdraw", "cut", "before_arrival"])
@pytest.mark.parametrize("intermediate", [True, False])
def test_no_velocity_resurrection(
    runtime: Evidence, case: str, intermediate: bool
) -> None:
    k = 40 if case in ("lag", "before_arrival") else 8
    f = tracker(runtime, replace(POLICY, max_rows=9 if case == "cap" else 50))
    t = stamp(k).stamp_ns
    first = anchor(0, "hallway" if case == "cut" else "station")
    f.insert(first, NS)
    for i in range(k):
        f.insert(pair(i), stamp(i + 1).stamp_ns)
    if intermediate:
        assert f.solve(t) is None and f.query(t) is None
    arrival = t + int(case == "before_arrival")
    f.insert(anchor(k, x=1.1), arrival)
    if intermediate:
        assert f.query(arrival) is None
    if case == "withdraw":
        f.retract(first.end, arrival)
    if case == "cut":
        f.cut("hallway")
    for now in [arrival, t + 1, t + 1, t + 30000000]:
        s = f.solve(now)
        assert s and s.times == (t,) and s.joint.mean.tolist() == [1.1]
        assert s.joint.covariance is None
        assert f.query(now) is None
    # Only fresh displacement may estimate velocity, including a reversal.
    fresh = pair(k, ds=-0.01)
    end = fresh.end.stamp_ns
    f.insert(fresh, end)
    result = f.query(end)
    assert result and result["observed_ns"] == end
    assert result["state"] == pytest.approx([1.09, -0.2])
    expected = fit([anchor(k, x=1.1), fresh], POLICY)
    sv = expected.state(end)
    np.testing.assert_allclose(result["covariance"], sv.cross(sv).ravel(), atol=1e-14)
    assert len(result["fusion"]["observations"]) == 2
    forecast = f.query(end + 1)
    assert forecast and forecast["prediction"] and forecast["anchor_ns"] == t
    assert forecast["observed_ns"] == end and f.query(end + 1) == forecast


def test_original_window_retraction_removes_both_incident_edges() -> None:
    w = window()
    now = stamp(8).stamp_ns
    for r in [anchor(0), *[pair(i) for i in range(8)], anchor(8, x=1.1)]:
        w.insert(r, now)
    w.retract(stamp(0), now)
    s = w.solve(now)
    assert s and s.rows == (anchor(8, x=1.1),)
    with pytest.raises(ValueError):
        w.insert(pair(0), now)


def test_delayed_support_and_rewithdrawal(runtime: Evidence) -> None:
    t = stamp(8).stamp_ns
    f = tracker(runtime)
    f.insert(anchor(8), t)
    for i in reversed(range(8)):
        f.insert(pair(i), t)
        assert f.query(t) is None
    f.insert(anchor(0), t)
    assert f.query(t) is None
    # A fresh exact Hallway registration bridges the two supported spans.
    bridge = anchor(4, "hallway")
    f.insert(bridge, t + 1)
    restored = f.solve(t + 1)
    assert restored and len(restored.rows) == 11
    assert restored.times[0] == NS and restored.joint.factors["rail"][
        0, 0
    ] == pytest.approx(0.004)
    state = f.query(t + 1)
    assert state and state["state"][1] == pytest.approx(0.4)
    f.retract(bridge.end, t + 2)
    assert f.query(t + 2) is None
    f.cut("hallway")
    assert f.query(t + 3) is None


def test_asynchronous_anchor_and_cut(runtime: Evidence) -> None:
    t = stamp(8).stamp_ns
    f = tracker(runtime)
    h = anchor(7, "hallway", x=0.53)
    h = replace(h, end=replace(h.end, stamp_ns=t - 75000000))
    for r in [anchor(0), *[pair(i) for i in range(8)], anchor(8), h]:
        f.insert(r, t)
    # The 300–350 ms edge straddles the new support at 325 ms.
    s = f.solve(t)
    assert s and {r.key for r in s.rows} == {h.key, pair(7).key, anchor(8).key}
    assert s.state(t).mean == pytest.approx([0.56, 0.4])
    f.cut("station")
    remaining = f.solve(t)
    assert remaining and remaining.rows == (h,)
    assert f.query(t) is None


def test_any_order_with_row_eviction() -> None:
    t = stamp(8).stamp_ns
    for tail in itertools.permutations((pair(7), anchor(0), anchor(8), pair(0))):
        w = Window(replace(POLICY, max_rows=9), NS - 1, "world")
        w.bind("station", "E")
        for r in [*[pair(i) for i in range(1, 7)], *tail]:
            w.insert(r, t)
        s = w.solve(t)
        assert s and s.rows == (anchor(8),)


def test_boundary_and_gap() -> None:
    t = stamp(6).stamp_ns
    w = window()
    for r in [anchor(6), *[pair(i) for i in range(6)], anchor(0)]:
        w.insert(r, t)
    s = w.solve(t)
    assert s and len(s.rows) == 8
    w = window()
    # Without an observation across this gap, both anchors being fresh
    # does not establish continuity. A delayed edge can establish it.
    for r in [anchor(0), pair(5), anchor(6)]:
        w.insert(r, t)
    s = w.solve(t)
    assert s and s.rows == (anchor(6),)
    w.insert(pair(2), t)
    s = w.solve(t)
    assert s and len(s.rows) == 4
    with pytest.raises(ValueError):
        fit([pair(5), anchor(6)], POLICY)


def test_retained_subsets_against_interval_definition() -> None:
    # Enumerate all 512 possible retained sets. The independent reference
    # tries every potential starting fix and checks the whole suffix.
    p = replace(POLICY, gap_ns=75000000, blind_ns=100000000)
    rows = [anchor(i) for i in range(5)] + [pair(i) for i in range(4)]
    t = stamp(4).stamp_ns
    for bits in range(1 << len(rows)):
        w = Window(p, NS - 1, "world")
        w.bind("station", "E")
        for i, r in reversed(list(enumerate(rows))):
            if bits & (1 << i):
                w.insert(r, t)
        expected = set()
        for first in sorted(r.end.stamp_ns for r in w.rows.values() if not r.start):
            tail = [r for r in w.rows.values() if r.endpoints[0].stamp_ns >= first]
            times = sorted({pt.stamp_ns for r in tail for pt in r.endpoints})
            fixes = sorted(r.end.stamp_ns for r in tail if not r.start)
            if t - fixes[-1] > p.blind_ns or t - times[-1] > p.forecast_ns:
                continue
            if all(b - a <= p.gap_ns for a, b in zip(times, times[1:])) and all(
                b - a <= p.blind_ns for a, b in zip(fixes, fixes[1:])
            ):
                expected = {r.key for r in tail}
                break
        sol = w.solve(t)
        assert ({r.key for r in sol.rows} if sol else set()) == expected, bits
