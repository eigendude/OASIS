# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Initialize the shared controller outside the resident lease."""

from pathlib import Path

from oasis_perception.train.track import Track

from oasis_control.measurement.support import Row
from oasis_control.train.longitudinal import Plant
from oasis_control.train.production import installed
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import axle_load
from oasis_control.train.regulation import KNOTS
from oasis_control.train.regulation import MAXIMUM
from oasis_control.train.regulation import MINIMUM
from oasis_control.train.regulation import SLEW
from oasis_control.train.velocity.adapter import Adapter
from oasis_control.train.velocity.control import Controller
from oasis_control.train.velocity.control import Policy
from oasis_control.train.velocity.model import Profile


def build(path: Path, mode: str) -> tuple[Adapter, Profile]:
    """Create a private controller. No runtime profile reads or fitting."""
    t: Track = Track(path)
    parts: dict[str, Row] = installed()
    chord: float = parts["vehicles/yellow-boxcar"]["data"]["chord_m"]
    road: Road = axle_load(
        t.along, t.turn, t.contacts, spacing_mm=0.5, chord_mm=chord * 1000
    )
    profile: Profile = Profile.parse(parts["effective/yellow-m01"]["data"]["profile"])
    plant: Plant = profile.plant(road, 0.01)
    # 2J.6 pilot. 400 ms nominal change interval including confirmation,
    # 90 counts/(m/s) and 85 counts/m for about one second of integral trim
    policy: Policy = Policy(
        tuple(range(MINIMUM, MAXIMUM + 1)),
        0.4,
        tuple(speed for speed, _ in KNOTS),
        tuple(p for _, p in KNOTS),
        86,
        90.0,
        85.0,
        1e-6,
        1.0,
    )
    return Adapter(Controller(mode, plant, policy), 0.25, 0.12, SLEW), profile
