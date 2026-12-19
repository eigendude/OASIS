################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Reproducible observation delivery and truth checks, outside the controller."""

from __future__ import annotations

import argparse
import heapq
import json
from collections import deque
from collections.abc import Iterable
from collections.abc import Iterator
from dataclasses import dataclass
from dataclasses import field
from dataclasses import replace
from math import floor
from pathlib import Path
from typing import Any

from oasis_control.train.control import PERIOD
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import CAPACITY
from oasis_control.train.estimate import Estimate
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import Plane
from oasis_control.train.report import Report
from oasis_control.train.simulate import GOAL
from oasis_control.train.simulate import LENGTH
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment


DELAYS: tuple[float, ...] = (0.1, 0.25, 0.5, 0.75, 1, 2)
CASES: tuple[str, ...] = tuple(str(x) for x in DELAYS) + (
    "variable",
    "burst",
    "reorder",
    "drops",
    "outage",
    "missed dock",
    "recovery",
)


def trace(path: Path, kind: str = "view") -> tuple[tuple[float, float], ...]:
    """Preserve exposure spacing and age together, including worker gaps."""
    frames: list[tuple[int, int]] = []
    with path.open() as stream:
        for line in stream:
            row: dict[str, Any] = json.loads(line)
            frames.extend(
                (r["source"], row["wall"]) for r in row["inputs"] if r["kind"] == kind
            )
    frames.sort()
    if len(frames) < 2:
        raise ValueError("Need two camera observations")
    return tuple(
        ((b - a) / 1e9, (end - a) / 1e9) for (a, end), (b, _) in zip(frames, frames[1:])
    )


@dataclass
class Delivery:
    """Bounded transport simulator, alternating frame rates and transit times."""

    case: str
    measured: tuple[tuple[float, float], ...] = ()
    due: float = 0
    n: int = 0
    pending: list[tuple[float, int, Sample[View]]] = field(default_factory=list)
    blackout: float | None = None

    def deliver(self, i: Inputs, phase: str) -> Inputs:
        t: float = i.now
        if i.view and t >= self.due:
            n: int = self.n
            self.n += 1
            # Nominal 15 Hz sampled at the next available plant tick
            spacing: float = 1 / 15
            delay: float = 0.25
            drop: bool = False
            if self.measured:
                spacing, delay = self.measured[n % len(self.measured)]
            elif self.case == "variable" or self.case == "recovery" and t >= 5:
                delay = DELAYS[(n // 11) % len(DELAYS)]
            elif self.case == "recovery":
                delay = 0.25
            elif self.case == "burst":
                # Release a second of exposures in one batch
                delay = 1 - t % 1
            elif self.case == "reorder":
                delay = 1 if n % 3 == 0 else 0.1
            elif self.case == "drops":
                drop = n % 4 == 0
            elif self.case == "outage":
                drop = 35 <= t < 85
            elif self.case == "missed dock":
                if (
                    self.blackout is None
                    and phase == "approach"
                    and t > 0
                    and i.view.value.rear is not None
                    and i.view.value.rear > 0
                ):
                    self.blackout = t
                drop = self.blackout is not None and t - self.blackout < 20
            else:
                delay = float(self.case)
            self.due += spacing
            if not drop and len(self.pending) < CAPACITY:
                ready: float = t + delay
                heapq.heappush(
                    self.pending, (ready, n, Sample(t, ready, ready, i.view.value))
                )
        batch: list[Sample[View]] = []
        while self.pending and self.pending[0][0] <= t and len(batch) < BATCH:
            batch.append(heapq.heappop(self.pending)[2])
        return replace(i, view=None, views=tuple(batch))


def trial(
    case: str,
    measured: tuple[tuple[float, float], ...] = (),
    *,
    history: tuple[tuple[float, float], ...] = (),
    plane: Plane = Plane(),
    departure_mm: float | None = None,
) -> dict[str, Any]:
    q: Delivery = Delivery(case, measured)
    evidence: Delivery | None = Delivery(case, history) if history else None
    c: Controller = experiment(plane=plane)
    p: Plant = Plant()
    r: Report = Report()
    truth: deque[float] = deque(maxlen=4)
    error: list[float] = []
    radii: list[float] = []
    score: list[float] = []
    invalid: int = 0
    edges: int = 0
    passes: int = 0
    prior: int = 0
    brake: float = 0
    # Bound the offline benchmark even when too few crossings survive
    for tick in range(int(7200 / PERIOD)):
        t: float = tick * PERIOD
        fault: str = ""
        if case == "recovery":
            if t < 5:
                fault = "hill"
            elif 60 <= t < 60.5:
                fault = "feedback"
            elif 150 <= t < 150.5:
                fault = "freeze"
        old: float = p.distance
        actual: Inputs = p.advance(t, fault)
        if fault == "freeze":
            continue
        if (
            departure_mm is not None
            and actual.view
            and actual.view.value.rear is not None
            and actual.view.value.rear < -departure_mm
        ):
            actual = replace(actual, view=replace(actual.view, value=View(None, True)))
        i: Inputs = q.deliver(actual, c.motion.phase)
        if case == "shared" and i.views:
            latest: Sample[View] = max(i.views, key=lambda f: f.source)
            i = replace(
                i, views=(latest,), history=tuple(f for f in i.views if f is not latest)
            )
        elif evidence is not None:
            i = replace(i, history=evidence.deliver(actual, c.motion.phase).views)
        d: Decision = c.tick(i)
        r.record(i, d, c)
        p.write(t, d.pwm)
        # The plant's unwrapped coordinate is never an estimator input
        turn: int = floor((p.distance + plane.position) / LENGTH)
        if turn > floor((old + plane.position) / LENGTH) and old > 0:
            passes += int(d.phase in ("approach", "dock"))
            mark: float = turn * LENGTH - plane.position
            truth.append(t - PERIOD * (p.distance - mark) / (p.distance - old))
        if d.crossing is not None:
            edges += 1
        if c.study.scored > prior:
            prior = c.study.scored
            if len(truth) < 2:
                invalid += 1
            else:
                difference: float = abs(
                    c.study.laps[-1].seconds - (truth[-1] - truth[-2])
                )
                score.append(difference)
                invalid += int(difference > PERIOD)
        state: Estimate | None = c.motion.timeline.estimate
        if state and actual.view and actual.view.value.rear is not None and d.pwm:
            error.append(abs(state.x - actual.view.value.rear))
            radii.append(state.radius)
        if d.phase == "brake" and not brake:
            brake = t
        if d.phase in ("hold", "parked"):
            break

    def stats(xs: list[float]) -> list[float]:
        ordered: list[float] = sorted(xs)
        return (
            [round(ordered[round((len(xs) - 1) * p)], 3) for p in (0.5, 0.95, 1)]
            if xs
            else []
        )

    return {
        "case": case,
        "phase": d.phase,
        "reason": d.reason,
        "elapsed": round(t, 3),
        "zero_s": round(r.waiting, 3),
        "acquire_s": round(r.acquiring, 3),
        "verify_s": round(t - brake, 3) if brake else None,
        "stops": r.avoidable,
        "recoveries": sum(e.progress_s is not None for e in r.events),
        "laps": prior,
        "excluded": c.study.excluded,
        "bad_scores": invalid,
        "score_error_ms": stats([x * 1000 for x in score]),
        "edges": edges,
        "exclusions": dict(c.study.exclusions),
        "rejected": dict(c.passages.rejected),
        "lost": dict(c.passages.lost),
        "nominal_mm": c.progress.nominal_mm,
        "since": c.progress.since,
        "needed": c.progress.needed,
        "focus": c.progress.focus,
        "reordered": c.motion.timeline.reordered,
        "missed_dock": passes,
        "prediction_mm": stats(error),
        "radius_mm": stats(radii),
        "outside": sum(e > u for e, u in zip(error, radii, strict=True)),
        "predictions": len(error),
        "park_error_mm": (
            round(LENGTH / 2 - (p.distance + LENGTH / 2) % LENGTH - GOAL, 3)
            if d.phase == "parked"
            else None
        ),
    }


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", type=Path, nargs="*")
    args: argparse.Namespace = parser.parse_args()
    baseline: float = trial("0")["elapsed"]
    for name in ("0", *CASES, *args.traces):
        result: dict[str, Any] = trial(
            str(name), trace(name) if isinstance(name, Path) else ()
        )
        result["extra_s"] = round(result["elapsed"] - baseline, 3)
        print(json.dumps(result), flush=True)


def recorded(plant: Plant, decisions: Iterable[Inputs]) -> Iterator[Inputs]:
    """Re-drive a continuous simulated plant on one recorded Station clock.

    Write the decision to the plant after each yield. Sample its independent
    state at acquisition, including when an earlier exposure arrives late.
    Preserve missing inputs, ordering, camera gaps and electrical batching.
    Keep the original time base. Do not wrap a short trace to fill a run.
    """
    history: deque[Plant] = deque([replace(plant)], maxlen=512)
    previous: float = plant.last

    def at(t: float) -> Inputs:
        for p in reversed(history):
            if p.last <= t:
                return replace(p).advance(t)
        raise ValueError("source outside plant history")

    def image(x: Sample[View]) -> Sample[View]:
        exposure = at(x.source).view
        assert exposure
        return replace(x, value=exposure.value)

    def load(x: Sample[Feed]) -> Sample[Feed]:
        pair = at(x.source).feed
        assert pair
        return replace(x, value=replace(pair.value, alarm=x.value.alarm))

    def voltage(x: Sample[Rail]) -> Sample[Rail]:
        rail = at(x.source).rail
        assert rail
        return replace(x, value=Rail(None, rail.value.volts))

    for i in decisions:
        if i.now <= previous:
            raise ValueError("replay requires ordered decisions")
        previous = i.now
        plant.advance(i.now)
        yield replace(
            i,
            view=image(i.view) if i.view else None,
            views=tuple(map(image, i.views)),
            history=tuple(map(image, i.history)),
            feed=load(i.feed) if i.feed else None,
            feeds=tuple(map(load, i.feeds)),
            rail=voltage(i.rail) if i.rail else None,
            rails=tuple(map(voltage, i.rails)),
            audio=None,
        )
        history.append(replace(plant))
