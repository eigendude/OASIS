################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Post-validation timeline. No transport, image access or motion authority."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from dataclasses import field
from hashlib import sha256
from math import isfinite
from types import MappingProxyType
from typing import TYPE_CHECKING


def _positive(*values: int) -> None:
    if any(type(i) is not int or i <= 0 or i >= 2**63 for i in values):
        raise ValueError("Expected positive int64")


if TYPE_CHECKING:
    from .smoothing import Trajectory


Columns = Mapping[str, tuple[float, ...]]
Key = tuple[str, str, str]


def _names(*names: str) -> None:
    if not all(
        type(name) is str and name and not name.startswith("@") for name in names
    ):
        raise ValueError("Missing or reserved source identity")


def _freeze(columns: Columns) -> Columns:
    _names(*columns)
    result: dict[str, tuple[float, ...]] = {}
    for name, a in columns.items():
        if not len(a) or not all(isfinite(v) for v in a):
            raise ValueError("Invalid signed basis")
        result[name] = tuple(map(float, a))
    return MappingProxyType(result)


@dataclass(frozen=True)
class Policy:
    """Review settings. Times in ns, acceleration density in m²/s³.

    max_standardized caps the whitened residual norm per sqrt(rank).
    blind_ns limits time from an actual absolute fix, gap_ns separates
    observed segments. These numerical checks confer no operating authority.
    """

    lag_ns: int
    blind_ns: int
    gap_ns: int
    forecast_ns: int
    density: float
    max_rows: int
    max_standardized: float

    def __post_init__(self) -> None:
        _positive(
            self.lag_ns, self.blind_ns, self.gap_ns, self.forecast_ns, self.max_rows
        )
        if max(self.blind_ns, self.gap_ns, self.forecast_ns) > self.lag_ns or not all(
            isfinite(x) and x > 0 for x in (self.density, self.max_standardized)
        ):
            raise ValueError("Invalid motion or retention model")


@dataclass(frozen=True)
class Exposure:
    """Original endpoint, under one immutable calibration and tracking epoch.

    epoch binds boot, publisher, generation, lens, survey, exact pose,
    placement, continuity segment, vehicle and unwrapped route branch.
    uid identifies the original exposure, stamp_ns its synchronized time,
    sensor_ns its source time. clock holds signed time corrections in
    seconds. pixels identifies the shared latent image perturbations.
    """

    camera: str
    epoch: str
    uid: str
    stamp_ns: int
    sensor_ns: int
    sequence: int
    exposure_ns: int
    clock: Columns
    pixels: str
    header_ns: int | None = None
    timing_unresolved: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        _names(self.camera, self.epoch, self.uid, self.pixels, *self.timing_unresolved)
        if self.header_ns is not None:
            _positive(self.header_ns)
        object.__setattr__(self, "timing_unresolved", frozenset(self.timing_unresolved))
        _positive(self.stamp_ns, self.sensor_ns, self.exposure_ns)
        if type(self.sequence) is not int or self.sequence < 0:
            raise ValueError("Invalid sequence")
        object.__setattr__(self, "clock", _freeze(self.clock))

    @property
    def key(self) -> Key:
        return self.camera, self.epoch, self.uid


@dataclass(frozen=True)
class Provenance:
    """Opaque immutable local evidence, shared by rows from one intake."""

    payload: bytes
    digest: str = field(init=False)

    def __post_init__(self) -> None:
        if type(self.payload) is not bytes or not self.payload:
            raise ValueError("Missing source evidence")
        self.payload.decode("utf-8")
        object.__setattr__(self, "digest", sha256(self.payload).hexdigest())


@dataclass(frozen=True)
class Reading:
    """An independently supported scalar after exact registration.

    No start means absolute unwrapped s. Otherwise metres is sB minus sA.
    Supply signed stochastic corrections in metres for the same global
    ordered columns, including both pixel blocks. No marginal velocity,
    forecast, sensitivity floor or studentized residual is an input here.
    Bounds are original nonnegative magnitudes in metres, never weights.
    """

    start: Exposure | None
    end: Exposure
    metres: float
    factors: Columns
    unresolved: frozenset[str]
    bounds: Mapping[str, float]
    provenance: Provenance | None = None

    def __post_init__(self) -> None:
        a, b = self.start, self.end
        _names(*self.unresolved, *self.bounds)
        if not isfinite(self.metres) or not all(
            isfinite(x) and x >= 0 for x in self.bounds.values()
        ):
            raise ValueError("Invalid measurement")
        if a and (
            (a.camera, a.epoch) != (b.camera, b.epoch)
            or a.sequence + 1 != b.sequence
            or a.stamp_ns >= b.stamp_ns
            or a.sensor_ns >= b.sensor_ns
            or a.uid == b.uid
            or a.pixels == b.pixels
        ):
            raise ValueError("Not a contiguous flow pair")
        factors: Columns = _freeze(self.factors)
        if any(t.pixels not in factors for t in self.endpoints) or not any(
            any(x) for x in factors.values()
        ):
            raise ValueError("Incomplete measurement error model")
        object.__setattr__(self, "factors", factors)
        object.__setattr__(self, "unresolved", frozenset(self.unresolved))
        object.__setattr__(self, "bounds", MappingProxyType(dict(self.bounds)))

    @property
    def endpoints(self) -> tuple[Exposure, ...]:
        return (self.start, self.end) if self.start else (self.end,)

    @property
    def key(self) -> tuple[Key, ...]:
        return tuple(t.key for t in self.endpoints)


def _order(row: Reading) -> tuple[int, bool]:
    return row.endpoints[0].stamp_ns, row.start is not None


class Window:
    """Exact-only fixed lag. Rebuild from originals, never from past queries."""

    def __init__(self, policy: Policy, start_ns: int, revision: str) -> None:
        _positive(start_ns)
        _names(revision)
        self.policy: Policy = policy
        self.optimized: bool = True
        self.withdrawals: int = 0
        self.revision: str = revision
        self.start: int = start_ns
        self.now: int = start_ns
        self.epochs: dict[str, str] = {}
        self.retired: set[tuple[str, str]] = set()
        self.rows: dict[tuple[Key, ...], Reading] = {}
        self.withdrawn: dict[Key, int] = {}
        self._solution: Trajectory | None = None

    def cut(self, camera: str) -> None:
        """Invalidate all affected edges on a bump, occlusion or stream cut."""
        old: str | None = self.epochs.pop(camera, None)
        if old is not None:
            self.withdrawals += 1
            self.retired.add((camera, old))
            self.rows = {k: r for k, r in self.rows.items() if r.end.camera != camera}
            self._solution = None

    def bind(self, camera: str, epoch: str) -> None:
        """Adopt an externally confirmed epoch, never infer one from arrival."""
        _names(camera, epoch)
        if (camera, epoch) in self.retired:
            raise ValueError("Retired epoch")
        if self.epochs.get(camera) != epoch:
            self.cut(camera)
            self.epochs[camera] = epoch

    def advance(self, now: int) -> None:
        """Expire support and reject reversed review clocks."""
        _positive(now)
        if now < self.now:
            raise ValueError("Clock reversal requires a fresh window")
        self.now = now
        cutoff: int = now - self.policy.lag_ns
        for key, r in list(self.rows.items()):
            if r.endpoints[0].stamp_ns < cutoff:
                del self.rows[key]
                self._solution = None
        self.withdrawn = {k: v for k, v in self.withdrawn.items() if v >= cutoff}

    def _check(self, t: Exposure) -> None:
        if (
            self.epochs.get(t.camera) != t.epoch
            or not self.start < t.stamp_ns <= self.now
            or self.now - t.stamp_ns > self.policy.lag_ns
        ):
            raise ValueError("Inactive or stale exposure")

    def retract(self, t: Exposure, now: int) -> None:
        """Tombstone the source exposure, including its two incident pairs."""
        self.advance(now)
        self._check(t)
        self.withdrawals += 1
        self.withdrawn[t.key] = t.stamp_ns
        self.rows = {k: r for k, r in self.rows.items() if t.key not in k}
        self._solution = None

    def insert(self, r: Reading, now: int) -> bool:
        """A delayed exact result retains its original times and identity."""
        self.advance(now)
        for t in r.endpoints:
            self._check(t)
            if t.key in self.withdrawn:
                raise ValueError("Withdrawn exposure")
        if r.start and r.end.stamp_ns - r.start.stamp_ns > self.policy.gap_ns:
            raise ValueError("Pair outside temporal support")
        if self.rows.get(r.key) == r:
            return False
        if r.key in self.rows:
            self.retract(r.end, now)
            raise ValueError("Inconsistent duplicate")
        for old in self.rows.values():
            for a in old.endpoints:
                for b in r.endpoints:
                    if (
                        a.camera == b.camera
                        and a != b
                        and (
                            a.uid == b.uid
                            or a.pixels == b.pixels
                            or (a.sequence - b.sequence) * (a.stamp_ns - b.stamp_ns)
                            <= 0
                            or (a.sensor_ns - b.sensor_ns) * (a.stamp_ns - b.stamp_ns)
                            <= 0
                        )
                    ):
                        self.cut(a.camera)
                        raise ValueError("Contradictory exposure identity or ordering")
        self.rows[r.key] = r
        while len(self.rows) > self.policy.max_rows:
            key: tuple[Key, ...] = min(
                self.rows, key=lambda k: (self.rows[k].endpoints[0].stamp_ns, k)
            )
            del self.rows[key]
        self._solution = None
        return r.key in self.rows

    def _supported(self) -> list[Reading]:
        """Latest forward-supported segment, reconstructed in exposure time.

        Absolute rows precede edges starting at the same instant. An edge
        covers both knots and cannot bridge a blind interval backwards.
        The covered end can be later than the next row's start when views
        overlap. Removal can revoke support, never grant earlier support.
        Delayed originals can close a gap, even after a provisional loss.
        """
        selected: list[Reading] = []
        anchor: int = 0
        through: int = 0
        for row in sorted(self.rows.values(), key=_order):
            start: int = row.endpoints[0].stamp_ns
            if (
                start - through > self.policy.gap_ns
                or start - anchor > self.policy.blind_ns
            ):
                selected.clear()
                through = 0
            if row.start is None:
                anchor = start
            elif not selected:
                continue
            selected.append(row)
            through = max(through, row.end.stamp_ns)
        if self.now - anchor > self.policy.blind_ns:
            return []
        return selected

    def solve(self, now: int) -> Trajectory | None:
        """Only the latest contiguous component may support a current query."""
        from .smoothing import fit

        self.advance(now)
        if not self.rows:
            return None
        if self._solution is None:
            selected: list[Reading] = self._supported()
            if not selected:
                return None
            if self.optimized:
                from .accelerated import supported

                self._solution = supported(selected, self.policy)
            else:
                self._solution = fit(selected, self.policy)
        sol: Trajectory = self._solution
        if (
            now - sol.anchor_ns > self.policy.blind_ns
            or now - sol.observed_ns > self.policy.forecast_ns
        ):
            return None
        return sol
