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
from dataclasses import replace
from pathlib import Path

import pytest

from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Motion
from oasis_control.train.delays import DELAYS
from oasis_control.train.estimate import LAG
from oasis_control.train.estimate import Response
from oasis_control.train.estimate import Timeline
from oasis_control.train.history import Exposure
from oasis_control.train.history import crossings
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment


def load(suffix: str) -> tuple[list[Exposure], list[list[float]]]:
    path: Path = next(Path(__file__).with_name("train").glob("*-" + suffix + ".jsonl"))
    with path.open() as stream:
        header: dict[str, list[list[float]]] = json.loads(next(stream))
        return [Exposure(*json.loads(row)) for row in stream], header["powered"]


@pytest.mark.parametrize("delay", (*DELAYS, None))
def test_same_exposures_same_lap(delay: float | None) -> None:
    frames, _ = load("93ad4495")
    base: int = frames[0].ns
    packets: list[Sample[View]] = []
    for n, f in enumerate(frames):
        t: float = (f.ns - base) / 1e9
        due: float = t + (delay if delay is not None else DELAYS[n % len(DELAYS)])
        packets.append(Sample(t, due, due, View(f.rear, f.clear)))
    packets.append(packets[17])
    packets.sort(key=lambda s: s.received, reverse=True)
    model = experiment().motion.limits.model
    q: Timeline = Timeline()
    edges: list[int] = []
    for k in range(1, int((packets[0].received + LAG + 1) * 20)):
        now: float = k / 20
        batch: list[Sample[View]] = []
        while packets and packets[-1].received <= now:
            batch.append(packets.pop())
        edge: float | None = q.update(Response(now, 57, 57, 2.5), tuple(batch), model)
        if edge is not None:
            edges.append(base + round(edge * 1e9))
    assert q.duplicates == 1
    assert q.reordered or delay is not None
    assert len(edges) == 2 and edges == crossings(frames)


def test_covered_entry_preserves_return_without_claiming_a_stall() -> None:
    frames, _ = load("ddda1b91")
    edges: list[int] = crossings(frames)
    assert len(edges) == 5
    assert [(b - a) / 1e9 for a, b in zip(edges, edges[1:])] == pytest.approx(
        [49.018797, 48.687741, 48.864391, 46.919195]
    )
    # Replay just the slow-to-resolve entry under simulated rolling load
    m: Motion = experiment().motion
    m.phase = "rolling"
    m.pwm = 53
    m.departed = True
    for f in frames:
        if abs(f.ns - edges[2]) > 2e9:
            continue
        t: float = (f.ns - edges[2]) / 1e9 + 3
        i: Inputs = Inputs(
            t,
            Sample(t, t, t, Rail(53, 2.32)),
            Sample(t, t, t, Feed(0.09, 0.11)),
            Sample(t, t, t, View(f.rear, f.clear)),
            True,
            True,
            True,
        )
        assert m.step(i, 53).pwm == 53


def test_clear_before_launch_cannot_score_departure() -> None:
    m: Motion = experiment().motion
    plant: Plant = Plant()
    for n in range(140):
        t: float = n * 0.05
        i: Inputs = plant.advance(t)
        if n < 2:
            i = replace(i, view=Sample(t, t, t, View(None, True)))
        d: Decision = m.step(i, 59)
        plant.write(t, d.pwm)
        assert d.crossing is None
    assert m.departed and m.phase == "launch"


def test_flying_and_queued_exposures() -> None:
    frames, powered = load("93ad4495")
    assert not powered
    a, b = crossings(frames)
    # Interpolation of the rear at print center uses a different definition
    # from the operator's board edge, within one nominal exposure
    assert (b - a) / 1e9 == pytest.approx(41.866166, abs=1 / 15)
    frames.insert(45, replace(frames[0], callback=frames[44].callback))
    assert crossings(frames) == [a, b]


@pytest.mark.parametrize(
    "suffix,loaded,departed",
    [("cca33a6e", True, False), ("b1818f49", False, False), ("2550450c", False, True)],
)
def test_start_evidence(suffix: str, loaded: bool, departed: bool) -> None:
    frames, powered = load(suffix)
    assert not crossings(frames)
    m: Motion = experiment().motion
    # Replay through the passive decision path. No applied count was sensed
    for f in frames:
        t: float = (f.callback - frames[0].ns) / 1e9
        view: Sample[View] = Sample(
            (f.ns - frames[0].ns) / 1e9, t, t, View(f.rear, f.clear)
        )
        assert not m.step(Inputs(t, view=view), 59).pwm
    assert m.pose.x is not None and frames[0].rear is not None
    assert (frames[0].rear - m.pose.x > 8) == departed
    stamp, count, volts, a, b = powered[-1]
    assert volts > 1 and count > 0 and stamp > 0
    assert Feed(a, b).loaded() == loaded
