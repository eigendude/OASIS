################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Synthetic inputs. No Station identity or approval."""

from __future__ import annotations

from typing import Any

import pytest
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.motor import components
from oasis_perception.qualification.motor import reuse
from synthetic import samples


def fixture() -> tuple[Record, Record, Record, Record, Record]:
    b, f = samples()
    i: Record = {
        k: k
        for k in "mount wheels coupler load heading pickups polarity wiring meters driver condition installation".split()
    }
    i.update(motor="01", unit="unit/01")
    limits: Record = {
        k: [0.001, 0.005]
        for k in "offset axle_spacing rolling_radius side band_height front_extent rear_extent".split()
    }
    p: Record = dict(
        qualification=digest(b),
        boxcar=components(f, i)["boxcar"],
        review="synthetic",
        accepted=True,
        sources=["other"],
        bounds_m=limits,
    )
    w: Record = dict(
        policy=digest(p),
        installation=digest(i),
        binding=f["binding"],
        epoch="now",
        clock=f["clock"],
        unit_evidence="label",
        setup_record="mechanical",
        identified=True,
        identity=i["unit"],
        inventory="01",
        withdrawn=False,
        installed_ns=5,
        observed_ns=199,
        until_ns=203,
        independent=["side/1"],
        independent_datum=True,
        bounds_m={k: [0.002, 0.004] for k in limits},
        unknown=[],
    )
    return b, f, i, p, w


def test_nine() -> None:
    b, f, i, p, w = fixture()
    groups: list[Record] = []
    for n in range(1, 10):
        i.update(motor=f"{n:02}", unit=f"unit/{n:02}", installation=str(n))
        w.update(installation=digest(i), identity=i["unit"], inventory=i["motor"])
        d: Record = reuse(b, f, 201, 1, "now", i, p, w)
        assert d["action"] == "review_geometry" and d["until_ns"] == 203
        assert not d["motion"] and not d["release"] and d["dynamics"] == "expired"
        groups.append(d["components"])
    for k in groups[0]:
        assert len({x[k] for x in groups}) == (9 if k in ("mount", "dynamics") else 1)
    i["coupler"] = "removed"
    assert reuse(b, f, 201, 1, "now", i, p, w)["action"] == "hold"


@pytest.mark.parametrize(
    "key,value",
    [
        ("epoch", "old"),
        ("observed_ns", 202),
        ("installed_ns", 11),
        ("identified", 1),
        ("unknown", ["yaw"]),
        ("independent", ["frame/12"]),
        ("until_ns", 201),
        ("inventory", "06"),
        ("withdrawn", True),
        ("independent_datum", False),
    ],
)
def test_hold(key: str, value: Any) -> None:
    b, f, i, p, w = fixture()
    w[key] = [f["occupied"]["exposures"][0]] if key == "independent" else value
    assert reuse(b, f, 201, 1, "now", i, p, w)["action"] == "hold"


def test_targeted() -> None:
    b, f, i, p, w = fixture()
    del w["bounds_m"]["offset"]
    d: Record = reuse(b, f, 201, 1, "now", i, p, w)
    assert d["action"] == "observe" and d["unresolved"] == ["offset"]
    w["bounds_m"]["offset"] = [0, 0.003]
    assert reuse(b, f, 201, 1, "now", i, p, w)["action"] == "observe"
    w["bounds_m"]["offset"] = [0.006, 0.007]
    assert reuse(b, f, 201, 1, "now", i, p, w)["action"] == "hold"
    b["accepted"] = False
    assert reuse(b, f, 201, 1, "now", i, p, w)["optical"]["action"] == "hold"
