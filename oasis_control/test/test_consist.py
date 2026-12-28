################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Immutable bindings and synthetic common-rail physics."""

from __future__ import annotations

import json
from copy import deepcopy

import pytest

from oasis_control.train.consist import Consist
from oasis_control.train.consist import assemble
from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.registry import Row
from oasis_control.train.registry import assembly
from oasis_control.train.registry import component
from oasis_control.train.registry import invalidated
from oasis_control.train.registry import resolve
from oasis_control.train.registry import signed


def fixture(
    n: int = 1,
    *,
    payload: float = 0.0,
    sign: int = 1,
    gap: bool = False,
    open_last: bool = False,
    latency: float = 0.10,
    gain: float = 0.2,
) -> Row:
    """Synthetic two-car train, tracked stock last in the list."""

    def part(k: str, name: str, data: Row, dep: tuple[Row, ...] = ()) -> Row:
        return component(
            k,
            name,
            data,
            domain={"units": "SI"},
            status="synthetic",
            provenance="fixture",
            dependencies=dep,
        )

    car: Row = part(
        "vehicle",
        "box",
        {
            "chord_m": 0.12,
            "mass_kg": 0.5,
            "reflected_kg": 0.05,
            "rolling_n": 0.03,
            "breakaway_n": 0.01,
            "linear_ns_m": 0.015,
            "quadratic_ns2_m2": 0.001,
            "curve_nm": 0.013,
        },
    )
    parts: list[Row] = [car]
    units: list[Row] = []
    for i in range(2):
        mounts: list[Row] = []
        if i < n:
            params: Row = {
                "gain_n_v": gain if i else 0.2,
                "powered_ns_m": 0.3,
                "pickup": 1.0,
                "conductance_a_v": 0.2,
                "emf_vs_m": 1.0,
                "passive_ns_m": 0.04,
                "reflected_kg": 0.01,
            }
            m: Row = part("motor", str(i), {"identity": str(i), "parameters": params})
            parts.append(m)
            mounts = [
                {
                    "motor": m["id"],
                    "orientation": sign if i else 1,
                    "offset_m": 0.0,
                    "connected": not (open_last and i),
                    "gaps_m": [[0.1, 0.2]] if i and gap else [],
                }
            ]
        units.append(
            {
                "id": str(i),
                "vehicle": car["id"],
                "rear_offset_m": 0.4 if not i else 0.0,
                "payload_kg": payload if i else 0.0,
                "mounts": mounts,
            }
        )
    layout: Row = part(
        "consist", "test", {"tracked": "1", "units": units}, tuple(parts)
    )
    return assembly(
        "test",
        parts
        + [
            layout,
            part(
                "electrical",
                "rail",
                {"supply_v": 12.0, "driver_drop_v": 0.2, "source_ohm": 0.5},
            ),
            part("sensors", "cam", {"coverage": 0.8}),
            part("timing", "local", {"latency_s": latency}),
            part("track", "two", {"length_m": 1.0}),
        ],
    )


def rig(doc: Row, grade: float = 0.05) -> Consist:
    """A short winding with two individually weighted car locations."""
    road: Road = Road(1.0, (Section(0.0, 0.0, 0.0), Section(grade, 1.0, 0.0)))
    p = assemble(doc, {"vehicles/box": road})
    assert isinstance(p, Consist)
    return p


def test_registry() -> None:
    """Detect stale pins, duplicate devices and unsupported layouts."""
    doc: Row = fixture(2)
    assert resolve(json.loads(json.dumps(doc))) == resolve(doc)
    assert invalidated(doc, fixture(2, latency=0.2)) == ["timing/local"]
    assert invalidated(doc, fixture(2, gain=0.1)) == ["consists/test", "motors/1"]
    for wrong in ("motors/missing", "motors/0"):
        rows: list[Row] = deepcopy(doc["components"])
        r: Row = next(c for c in rows if c["kind"] == "consist")
        r["data"]["units"][1]["mounts"][0]["motor"] = wrong
        with pytest.raises(ValueError):
            resolve({**doc, "components": rows})
        r.update(signed(r))
        with pytest.raises(ValueError):
            assembly("test", rows)
    m: Row = next(c for c in doc["components"] if c["kind"] == "motor")
    m["data"]["parameters"]["gain_n_v"] *= 2
    m.update(signed(m))
    with pytest.raises(ValueError):
        assembly("test", doc["components"])


def test_common_input() -> None:
    """Extra powered units load the supply and add their own inertia."""
    x: State = State(0.15, 0.35)
    u: Input = Input(95)
    solo: Consist = rig(fixture())
    twin: Consist = rig(fixture(2))
    a = solo.breakdown(x, u)
    b = twin.breakdown(x, u)
    assert b.rail_v < a.rail_v
    assert b.rail_v == pytest.approx(11.8 * 95 / 255 - 0.5 * sum(b.current_a))
    assert a.traction_n[0] < sum(b.traction_n) < 2 * a.traction_n[0]
    assert twin.breakdown(x, Input(95, 4.0)).rail_v == 4.0
    assert twin.car.reflected == pytest.approx(0.12)
    assert rig(fixture(2, sign=-1)).breakdown(x, u).traction_n[1] < 0.0
    for doc in (fixture(2, open_last=True), fixture(2, gap=True)):
        z = rig(doc).breakdown(x, u)
        assert z.traction_n[1] == z.current_a[1] == 0.0
        assert z.resistance_n > a.resistance_n
    assert rig(fixture(2, gap=True)).breakdown(State(0.25, 0.35), u).traction_n[1] > 0.0
    assert rig(fixture(0)).acceleration(x, u) < 0.0
    assert rig(fixture(2, payload=0.2)).acceleration(x, u) < twin.acceleration(x, u)
    assert rig(fixture(2), 0.0).acceleration(x, u) > twin.acceleration(x, u)
    assert rig(fixture(2, latency=0.2)).advance(x, u, 0.5) == twin.advance(x, u, 0.5)


def test_effective_profile() -> None:
    """A pinned single-car fit supplies the normalized plant parameters."""
    parts: list[Row] = fixture()["components"]
    layout: Row = next(p for p in parts if p["kind"] == "consist")
    unit: Row = layout["data"]["units"][0]
    unit["rear_offset_m"] = 0.0
    layout["data"] = {"tracked": unit["id"], "units": [unit]}
    layout.update(signed(layout))
    profile: Row = {
        "schema": "oasis.offline.longitudinal/1",
        "effective_mass_normalization_kg": 1,
        "motor": "0",
        "consist": "test",
        "revision": "fit",
        "powered_only": True,
        "full_v": 10.0,
        "parameters": {
            "traction_m_s2_V": 0.4,
            "powered_s_inv": 0.2,
            "rolling_m_s2": 0.1,
            "linear_s_inv": 0.0,
            "bend_m2_s2": 0.0,
            "drag_m_inv": 0.0,
            "gravity_ratio": 0.75,
        },
        "covariance_order": ["traction_m_s2_V"],
        "conditional_covariance": [[0.001]],
    }
    fit: Row = component(
        "effective",
        "test",
        {"model_revision": "fit", "profile": profile},
        domain={"units": "SI"},
        status="synthetic",
        provenance="fixture",
        dependencies=tuple(parts),
    )
    road: Road = Road(1.0, (Section(0.0, 0.0, 0.0),))
    plant: Plant = assemble(assembly("test", [*parts, fit]), {"vehicles/box": road})
    assert plant.car.mass == 0.75
    assert plant.car.reflected == 0.25
    assert plant.acceleration(State(0.0, 1.0), Input(255)) == pytest.approx(3.7)


def test_signed_rail() -> None:
    """Compare both polarities and keep every physical pickup at its site."""
    from oasis_control.train.bidirectional import Dynamics
    from oasis_control.train.bidirectional import Segment
    from oasis_control.train.bidirectional import State as Signed

    a: Dynamics = Dynamics(rig(fixture(), 0.0), 1.0)
    b: Dynamics = Dynamics(rig(fixture(2), 0.0), 1.0)
    x: Signed = Signed(0.15, 0.0)
    u: Segment = Segment(0.1, 0.0, "drive", 95)
    y: float = b.acceleration(x, u)
    assert y == pytest.approx(-b.acceleration(x, Segment(0.1, 0.0, "drive", -95)))
    assert a.acceleration(x, u) < y
    assert b.plant.car.reflected > a.plant.car.reflected
