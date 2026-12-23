################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Combine compatible detections or use one fresh camera observation."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
from itertools import combinations
from math import hypot
from math import isfinite
from math import sqrt
from typing import Any

import numpy as np

from .flow import Fix
from .station import Station
from .track import Track


VIEWS: dict[str, int] = {"station": 1, "hallway": 2, "falcon": 4, "desk": 16}


class Consensus:
    """Short per-camera histories in nanoseconds. A miss clears that camera."""

    def __init__(
        self,
        track: Track,
        acceleration_sigma: float = 650.0,
        clock_sigma_s: float = 0.0,
        conservative: bool = False,
    ) -> None:
        # Unknown-drive acceleration scale in mm/s² from the scene model.
        # Clock mapping error is additional, conditional on measured sync.
        if not all(isfinite(x) and x >= 0 for x in (acceleration_sigma, clock_sigma_s)):
            raise ValueError("Invalid time uncertainty")
        self.acceleration: float = acceleration_sigma
        self.clock: float = clock_sigma_s
        self.conservative: bool = conservative
        self.epoch: int = 0
        self.used: dict[int, int] = {}
        self.track: Track = track
        self.latest: dict[str, int] = {}
        self.history: dict[str, deque[tuple[int, Fix]]] = {}

    def update(self, name: str, t: int, fix: Fix | None) -> None:
        if t <= self.latest.get(name, 0):
            return
        self.latest[name] = t
        samples: deque[tuple[int, Fix]] = self.history.setdefault(
            name, deque(maxlen=12)
        )
        if (
            fix is None
            or not np.isfinite([fix.s, fix.sigma]).all()
            or fix.sigma <= 0
            or (
                name == "station"
                and abs(self.track.delta(fix.s, self.track.along[1])) > Station.RANGE_MM
            )
        ):
            samples.clear()
        else:
            samples.append((t, replace(fix, cameras=VIEWS[name])))

    def sample(self, name: str, exposure: int, now: int) -> tuple[int, Fix] | None:
        """Fresh nearest detection from one view, or no candidate."""
        samples = self.history.get(name)
        limit: int = 650_000_000 if name == "falcon" else 333_000_000
        if not samples or not 0 <= now - self.latest[name] <= limit:
            return None
        t, fix = min(samples, key=lambda item: abs(item[0] - exposure))
        if name == "falcon" and t != exposure:
            return None
        if abs(t - exposure) > 100_000_000 or not 0 <= now - t <= 650_000_000:
            return None
        return t, fix

    def match(
        self, exposure: int, now: int, trace: dict[str, Any] | None = None
    ) -> Fix | None:
        """Consume one consensus. Read epoch for its effective time in ns."""
        if trace is not None:
            trace.update(
                trigger_ns=exposure,
                now_ns=now,
                latest=dict(self.latest),
                considered={},
                rejected=[],
                reason="trigger age",
            )
        if not 0 <= now - exposure <= 650_000_000:
            return None
        nearest: list[tuple[int, Fix]] = []
        for name in self.history:
            pair = self.sample(name, exposure, now)
            if trace is not None:
                trace["considered"][name] = pair
                trace["reason"] = "insufficient compatible views"
            if pair is not None:
                nearest.append(pair)

        # Prefer compatible observations. A single camera can supply only
        # its latest exposure, never an old sample from a delayed trigger.
        current = {VIEWS[name] for name, t in self.latest.items() if t == exposure}
        for count in range(len(nearest), 0, -1):
            best: Fix | None = None
            chosen: tuple[tuple[int, Fix], ...] = ()
            epoch: int = 0
            for group in combinations(nearest, count):
                if count == 1:
                    t, fix = group[0]
                    if (
                        t != exposure
                        or fix.cameras not in current
                        or now - t > 333_000_000
                    ):
                        continue
                reason: str = ""
                for (ta, a), (tb, b) in combinations(group, 2):
                    if abs(ta - tb) > 100_000_000:
                        reason = "span"
                    elif abs(self.track.delta(a.s, b.s)) > min(
                        90, 3 * hypot(a.sigma, b.sigma) + 18
                    ):
                        reason = "distance"
                # Old fixes may confirm visibility but supply no new precision
                new = tuple((t, f) for t, f in group if t > self.used.get(f.cameras, 0))
                if not reason and new:
                    stamp, candidate = self._combine(exposure, new)
                    if stamp > self.epoch:
                        if best is None or candidate.sigma < best.sigma:
                            best, epoch, chosen = candidate, stamp, group
                        continue
                    reason = "nonadvancing epoch"
                if trace is not None:
                    trace["rejected"].append(
                        (sum(f.cameras for _, f in group), reason or "reuse")
                    )
            if best is not None:
                self.epoch = epoch
                if trace is not None:
                    self._combine(
                        exposure,
                        tuple(
                            (t, f) for t, f in chosen if t > self.used.get(f.cameras, 0)
                        ),
                        trace,
                    )
                    trace.update(epoch_ns=epoch, reason="accepted", selected=chosen)
                # A reused exposure can corroborate a lock but carries no
                # weight in the new estimate. Report only contributing views
                mask: int = sum(
                    f.cameras for t, f in chosen if t > self.used.get(f.cameras, 0)
                )
                for t, f in chosen:
                    self.used[f.cameras] = max(self.used.get(f.cameras, 0), t)
                return replace(best, cameras=mask)
        return None

    def _combine(
        self,
        trigger: int,
        group: tuple[tuple[int, Fix], ...],
        trace: dict[str, Any] | None = None,
    ) -> tuple[int, Fix]:
        # Weighted time is exact for linear travel. Never convert absolute
        # ns to floating point. Curvature error is a/2 times temporal variance.
        anchor: float = group[0][1].s
        precision: list[float] = [1 / f.sigma**2 for _, f in group]
        total: float = sum(precision)
        weights: list[float] = [p / total for p in precision]
        epoch: int = trigger + round(
            sum(w * (t - trigger) for w, (t, _) in zip(weights, group))
        )
        s: float = anchor + sum(
            w * self.track.delta(f.s, anchor) for w, (_, f) in zip(weights, group)
        )
        curvature: float = (
            self.acceleration
            / 2
            * sum(w * ((t - epoch) * 1e-9) ** 2 for w, (t, _) in zip(weights, group))
        )
        # LK reports the mean over its interval, centered at the midpoint
        rates: list[float] = []
        for t, f in group:
            dt: float = (
                (t - epoch) - (t - f.flow_from_ns) / 2 if f.flow_from_ns else t - epoch
            ) * 1e-9
            valid: bool = (
                f.speed_sigma > 0 and isfinite(f.speed_sigma) and isfinite(f.speed)
            )
            rates.append(
                1 / hypot(f.speed_sigma, self.acceleration * dt) ** 2 if valid else 0.0
            )
        norm: float = sum(rates)
        velocity: list[float] = [p / norm if norm else 0.0 for p in rates]
        speed: float = sum(w * f.speed for w, (_, f) in zip(velocity, group) if w)
        # Equal-share scalar covariance intersection retains the precision
        # weighted means without claiming independent calibration errors
        count: int = len(group) if self.conservative else 1
        speeds: int = sum(p > 0 for p in rates) if self.conservative else 1
        if trace is not None:
            trace["position_mask"] = sum(f.cameras for _, f in group)
            trace["velocity_mask"] = sum(
                f.cameras for (_, f), r in zip(group, rates) if r
            )
            trace["weights"] = [
                {
                    "camera": f.cameras,
                    "source_ns": t,
                    "position": w,
                    "velocity": v,
                    "residual_mm": self.track.delta(f.s, s),
                    "offset_ns": t - epoch,
                }
                for w, v, (t, f) in zip(weights, velocity, group)
            ]
            trace["curvature_mm"] = curvature
        return epoch, Fix(
            s % self.track.length,
            hypot(sqrt(count / total), curvature, speed * self.clock),
            speed,
            sqrt(speeds / norm) if norm else -1.0,
        )
