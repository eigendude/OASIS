################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Closed evidence, with no decision clock, writer, hardware or simulated plant."""

from __future__ import annotations

from collections.abc import Iterable
from typing import Any

from oasis_control.train.control import Inputs
from oasis_control.train.electrical import Event
from oasis_control.train.electrical import History
from oasis_control.train.electrical import conflict
from oasis_control.train.motor01 import Lap
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane


def decode(row: dict[str, Any]) -> Inputs:
    data: dict[str, Any] = row["inputs"].copy()
    for name, cls in (("rail", Rail), ("feed", Feed), ("view", View)):
        sample: dict[str, Any] | None = data.get(name)
        if sample:
            data[name] = Sample(**dict(sample, value=cls(**sample["value"])))
    for key, kind in (("feeds", Feed), ("rails", Rail)):
        data[key] = tuple(
            Sample(**dict(x, value=kind(**x["value"]))) for x in data.get(key, ())
        )
    if data.get("audio"):
        data["audio"] = Sample(**data["audio"])
    for key in ("views", "history"):
        data[key] = tuple(
            Sample(**dict(x, value=View(**x["value"]))) for x in data.get(key, ())
        )
    return Inputs(**data)


def detect_crossings(
    frames: Iterable[Sample[View]],
    plane: Plane,
    launches: Iterable[float] = (0,),
    *,
    spatial: bool = False,
) -> list[tuple[float, float]]:
    """Canonicalize once for a closed clip. No live buffer or latency cut."""
    views: dict[float, View] = {}
    for f in frames:
        if f.done is not None and 0 <= f.source <= f.received <= f.done:
            if views.setdefault(f.source, f.value) != f.value:
                views[f.source] = View(None, None)
    detector: Passages = Passages(
        plane, launches=sorted(set(launches)), spatial=spatial
    )
    result: list[tuple[float, float]] = []
    for t, v in sorted(views.items()):
        detector.advance_launch(t)
        if detector.start >= 0:
            edge: float | None = detector.observe(Sample(t, t, t, v))
            if edge is not None and detector.radius is not None:
                result.append((edge, detector.radius))
    return result


def measure_laps(
    crossings: Iterable[tuple[float, float]],
    commands: Iterable[tuple[float, int]],
    electrical: Iterable[tuple[float, Event]],
    study: Study,
    cap: float,
) -> list[Lap]:
    """Independent batch join. Share the physical tests and experiment rules."""
    events: dict[tuple[float, int], Event] = {}
    for stream in (electrical, commands):
        for t, v in stream:
            key: tuple[float, int] = (
                t,
                2 if isinstance(v, int) else int(isinstance(v, Feed)),
            )
            if events.setdefault(key, v) != v:
                events[key] = conflict(v)
    ordered = iter(sorted(events.items()))
    current = next(ordered, None)
    h: History = History()
    result: list[Lap] = []
    for edge, radius in sorted(set(crossings)):
        while current and current[0][0] <= edge:
            (t, _), value = current
            if not isinstance(value, int) or value != h.response.step.pwm:
                h.consume(study, t, value, cap)
            current = next(ordered, None)
        before: int = study.scored
        h.cross(study, edge, radius)
        if study.scored > before:
            result.append(study.laps[-1])
        if study.stage in ("hold", "park"):
            break
    return result


def reconstruct(
    records: Iterable[tuple[Inputs, int]], study: Study, cap: float, plane: Plane
) -> list[Lap]:
    """Replay actual command history and all observations on one station clock."""
    commands: list[tuple[float, int]] = []
    events: list[tuple[float, Event]] = []
    frames: list[Sample[View]] = []
    launches: list[float] = []
    for i, pwm in sorted(records, key=lambda row: row[0].now):
        if not commands or pwm != commands[-1][1]:
            if pwm and (not commands or not commands[-1][1]):
                launches.append(i.now)
            commands.append((i.now, pwm))
        for sample in i.electrical():
            if (
                sample
                and sample.done is not None
                and 0 <= sample.source <= sample.received <= sample.done <= i.now
            ):
                events.append((sample.source, sample.value))
        for f in i.views + i.history + ((i.view,) if i.view else ()):
            if f.done is not None and f.done <= i.now:
                frames.append(f)
    return measure_laps(
        detect_crossings(frames, plane, launches), commands, events, study, cap
    )
