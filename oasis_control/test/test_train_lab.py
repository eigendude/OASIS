################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import json
import random
from dataclasses import asdict
from dataclasses import replace

import pytest

from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.control import Inputs
from oasis_control.train.motor01 import Lap
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.replay import decode
from oasis_control.train.replay import reconstruct
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment


@pytest.mark.parametrize("seed", range(9))
def test_closed_reference(seed: int) -> None:
    rng = random.Random(seed)
    c = experiment(plane=STATION_PLANE)
    p = Plant(
        gain=0.94 + seed * 0.015, inertia=0.32 + 0.04 * seed, brake=0.1 + 0.005 * seed
    )
    pending: list[Sample[View]] = []
    archive: list[tuple[Inputs, int]] = []
    for n in range(3000):
        now: float = 0.05 * n
        i = p.advance(now)
        assert i.view and i.rail
        if rng.random() < 0.96:
            done = now + rng.uniform(0, 3.8)
            pending.extend(
                [replace(i.view, received=done, done=done)]
                * (1 + int(rng.random() < 0.3))
            )
        delivered = tuple(f for f in pending if (f.done or 0) <= now)
        pending = [f for f in pending if (f.done or 0) > now]
        i = replace(
            i,
            views=delivered,
            view=None,
            rail=replace(i.rail, value=Rail(None, p.volts)),
        )
        d = c.tick(i)
        p.write(now, d.pwm)
        if seed == 0:
            i = decode(json.loads(json.dumps({"inputs": asdict(i)})))
        archive.append((i, d.pwm))
        if p.count == 64:
            break
    assert p.count == 64 and c.study.scored == 2
    rng.shuffle(archive)

    def reference() -> list[Lap]:
        return reconstruct(archive, Study(c.study.settings), 0.35, STATION_PLANE)

    assert reference() == list(c.study.laps)
    # A conflicting late reading in the second interval only.
    i, pwm = next(pair for pair in archive if pair[0].now == 100)
    assert i.rail
    archive.append((replace(i, rail=replace(i.rail, value=Rail(None, 0))), pwm))
    assert reference() == [c.study.laps[0]]
    assert (
        reconstruct(
            ((replace(i, rail=None), n) for i, n in archive),
            Study(c.study.settings),
            0.35,
            STATION_PLANE,
        )
        == []
    )
