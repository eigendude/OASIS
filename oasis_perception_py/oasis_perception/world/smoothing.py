################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Diffuse constant-velocity smoothing with signed, possibly singular noise.

N spans contrasts orthogonal to initial position and velocity. For latent
unit errors e, the trajectory is D beta + G e. Observed y plus signed
correction E e equals H times this trajectory. Thus N.T (E - H G) e
equals -N.T y. Condition once on those contrasts, keeping the original
column basis. No inverse of the measurement covariance or variance floor.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import replace
from hashlib import sha256

import numpy as np

from .factors import Estimate
from .rail import crossing
from .rail import difference
from .rail import speed
from .travel import Policy
from .travel import Reading


class Conflict(ValueError):
    """No consistent answer under the supplied factors."""


def _seconds(a: int, b: int) -> Estimate:
    return Estimate(np.array([(b - a) * 1e-9]))


@dataclass(frozen=True)
class Trajectory:
    """A single joint solution. Compare knots from this solution together."""

    rows: tuple[Reading, ...]
    times: tuple[int, ...]
    joint: Estimate
    nis: float
    rank: int
    anchor_ns: int
    observed_ns: int
    policy: Policy
    weights: np.ndarray

    def state(self, stamp: int) -> Estimate:
        """Position and velocity or position alone at first acquisition."""
        i: int = self.times.index(stamp)
        stride: int = self.joint.size // len(self.times)
        return self.joint.select(list(range(i * stride, (i + 1) * stride)))

    def position(self, stamp: int) -> Estimate:
        return self.state(stamp).select([0])

    def change(self, a: int, b: int) -> Estimate:
        if a >= b:
            raise ValueError("Nonpositive interval")
        return difference(self.position(b), self.position(a))

    def acceleration(self, a: int, b: int, c: int) -> Estimate:
        """Secant acceleration from three direct times, never from forecasts."""
        if not a < b < c <= self.observed_ns:
            raise ValueError("Unsupported acceleration")
        u, v, w = self.position(a), self.position(b), self.position(c)
        return speed(
            speed(u, v, _seconds(a, b)),
            speed(v, w, _seconds(b, c)),
            Estimate(np.array([(c - a) * 0.5e-9])),
        )

    def passage(
        self, a: int, b: int, plane: Estimate, *, direction: int | None = None
    ) -> Estimate:
        """Bracket seconds from this joint solution's first knot."""
        if not a < b <= self.observed_ns or plane.size != 1:
            raise ValueError("Invalid passage")
        x, y = self.position(a), self.position(b)
        if self.times.index(b) != self.times.index(a) + 1 or (
            direction is not None
            and (direction not in (-1, 1) or direction * (y.mean[0] - x.mean[0]) <= 0)
        ):
            raise ValueError("Require adjacent knots and consistent direction")
        if (x.mean[0] - plane.mean[0]) * (y.mean[0] - plane.mean[0]) >= 0:
            raise ValueError("No strict bracket")
        t: Estimate = crossing(x, y, _seconds(a, b), plane)
        t.mean += _seconds(self.times[0], a).mean
        t.unresolved |= {"within-bracket motion"}
        return t

    def predict(self, *queries: int) -> Trajectory:
        """Joint future knots. Add no data or exposure support."""
        if (
            not queries
            or self.joint.size == 1
            or any(
                type(t) is not int
                or t <= self.observed_ns
                or t - self.observed_ns > self.policy.forecast_ns
                or t - self.anchor_ns > self.policy.blind_ns
                for t in queries
            )
        ):
            raise ValueError("Prediction outside support")
        if len(queries) > self.policy.max_rows or self.times[-1] != self.observed_ns:
            raise ValueError("Request all forecasts from the observed solution")
        future = tuple(sorted(set(queries)))
        d, g = _process((self.observed_ns, *future), self.policy.density)
        size = self.joint.size
        transition = np.eye(size + len(future) * 2, size)
        transition[size:, -2:] = d[2:]
        factors = {k: transition @ a for k, a in self.joint.factors.items()}
        key = sha256(
            repr((self.policy.density, self.times, future)).encode()
        ).hexdigest()
        factors["@forecast/" + key] = np.pad(g[2:], ((size, 0), (0, 0)))
        return replace(
            self,
            times=self.times + future,
            joint=Estimate(
                transition @ self.joint.mean, factors, self.joint.unresolved
            ),
            weights=transition @ self.weights,
        )


def _process(times: tuple[int, ...], density: float) -> tuple[np.ndarray, np.ndarray]:
    """Integrated white acceleration, continuous time in seconds."""
    n: int = len(times)
    if n == 1:
        return np.ones((1, 1)), np.zeros((1, 0))
    d: np.ndarray = np.zeros((2 * n, 2))
    g: np.ndarray = np.zeros((2 * n, 2 * n - 2))
    d[0::2, 0] = 1
    d[0::2, 1] = (np.array(times, dtype=np.int64) - times[0]) * 1e-9
    d[1::2, 1] = 1
    for i in range(0, 2 * n - 2, 2):
        t: float = (times[i // 2 + 1] - times[i // 2]) * 1e-9
        g[i + 2 : i + 4] = np.array([[1.0, t], [0.0, 1.0]]) @ g[i : i + 2]
        # Closed Cholesky of q [[dt³/3,dt²/2],[dt²/2,dt]]
        g[i + 2 : i + 4, i : i + 2] = np.sqrt(density * t) * np.array(
            [[t / np.sqrt(3.0), 0.0], [np.sqrt(3.0) / 2.0, 0.5]]
        )
    return d, g


def _columns(rows: tuple[Reading, ...]) -> dict[str, slice]:
    result: dict[str, slice] = {}
    offset: int = 0
    for r in rows:
        for group in (r.factors, *(t.clock for t in r.endpoints)):
            for name in sorted(group):
                width: int = len(group[name])
                if name not in result:
                    result[name] = slice(offset, offset + width)
                    offset += width
                elif width != result[name].stop - result[name].start:
                    raise ValueError("Mismatched latent dimensions")
    return result


def _condition(
    x: np.ndarray, y: np.ndarray, d: np.ndarray, g: np.ndarray, r: np.ndarray
) -> tuple[np.ndarray, np.ndarray, float, int]:
    # Orthonormal residual contrasts avoid counting duplicated observations
    q, u = np.linalg.qr(x, mode="complete")
    k: int = x.shape[1]
    if len(y) < k or np.linalg.matrix_rank(u[:k]) < k:
        raise Conflict("Unanchored trajectory")
    base: np.ndarray = d @ np.linalg.solve(u[:k], q[:, :k].T)
    n: np.ndarray = q[:, k:].T
    nuisance: np.ndarray = n @ r
    left, s, right = np.linalg.svd(nuisance, full_matrices=False)
    tol: float = np.finfo(float).eps * max(r.shape) * np.linalg.norm(r) * 8
    rank: int = int(np.sum(s > tol))
    projection: np.ndarray = left[:, :rank].T @ n
    if np.linalg.norm(n @ y - left[:, :rank] @ (projection @ y)) > 1e-11 * (
        1 + np.linalg.norm(y)
    ):
        raise Conflict("Contradiction in a deterministic contrast")
    whitener: np.ndarray = projection / s[:rank, None]
    innovations: np.ndarray = whitener @ y
    gain: np.ndarray = base - ((base @ r + g) @ right[:rank].T) @ whitener
    return gain, gain @ r + g, float(innovations @ innovations), rank


def fit(observations: list[Reading], policy: Policy) -> Trajectory:
    """Solve one connected post-validation segment in an unwrapped branch."""
    rows: tuple[Reading, ...] = tuple(
        sorted(observations, key=lambda r: (r.end.stamp_ns, r.key))
    )
    anchors: list[int] = [r.end.stamp_ns for r in rows if r.start is None]
    if (
        not anchors
        or len(rows) > policy.max_rows
        or len({r.key for r in rows}) != len(rows)
    ):
        raise ValueError("Unanchored, duplicate or oversized segment")
    actual: tuple[int, ...] = tuple(
        sorted({t.stamp_ns for r in rows for t in r.endpoints})
    )
    if actual[-1] - actual[0] > policy.lag_ns or any(
        b - a > policy.gap_ns for a, b in zip(actual, actual[1:])
    ):
        raise ValueError("Disconnected support")
    if (
        actual[0] < anchors[0]
        or actual[-1] - anchors[-1] > policy.blind_ns
        or any(
            t.start and t.end.stamp_ns - t.start.stamp_ns > policy.gap_ns for t in rows
        )
        or any(b - a > policy.blind_ns for a, b in zip(anchors, anchors[1:]))
    ):
        raise ValueError("Lost absolute support")
    times: tuple[int, ...] = actual
    d, basis = _process(times, policy.density)
    index: dict[int, int] = {v: i * d.shape[1] for i, v in enumerate(times)}
    h: np.ndarray = np.zeros((len(rows), len(d)))
    y: np.ndarray = np.array([r.metres for r in rows])
    columns: dict[str, slice] = _columns(rows)
    start: int = max(c.stop for c in columns.values())
    if basis.size:
        key: str = sha256(repr((policy.density, times)).encode()).hexdigest()
        columns["@motion/" + key] = slice(start, start + basis.shape[1])
    g: np.ndarray = np.pad(basis, ((0, 0), (start, 0)))
    e: np.ndarray = np.zeros((len(rows), g.shape[1]))
    clocks: list[tuple[int, int, float, slice, np.ndarray]] = []
    unknown: set[str] = {"conditional acceleration process"}
    for i, row in enumerate(rows):
        unknown.update(row.unresolved)
        for name, col in row.factors.items():
            e[i, columns[name]] = col
        for endpoint in row.endpoints:
            unknown.update(endpoint.timing_unresolved)
            j: int = index[endpoint.stamp_ns]
            sign: float = 1.0 if endpoint is row.end else -1.0
            h[i, j] = sign
            for name, col in endpoint.clock.items():
                if len(times) > 1:
                    clocks.append((i, j + 1, sign, columns[name], np.asarray(col)))
                else:
                    unknown.add("clock without observable speed")
    static: np.ndarray = e - h @ g
    state: np.ndarray = np.zeros(len(d))
    # A time correction moves the nominal-time coordinate by -v dt.
    # Iterate until the weighting no longer changes the state materially.
    for _ in range(10):
        r: np.ndarray = static.copy()
        for i, j, sign, block, clock in clocks:
            r[i, block] -= sign * state[j] * clock
        gain, factors, nis, rank = _condition(h @ d, y, d, g, r)
        updated: np.ndarray = gain @ y
        if not clocks or np.allclose(updated, state, atol=1e-11, rtol=1e-9):
            break
        state = updated
    else:
        raise Conflict("Clock linearization did not settle")
    if nis > policy.max_standardized**2 * rank:
        raise Conflict("Inconsistent joint observations")
    result: Estimate = Estimate(
        updated,
        {name: factors[:, c] for name, c in columns.items()},
        frozenset(unknown),
    )
    return Trajectory(
        rows, times, result, nis, rank, max(anchors), actual[-1], policy, gain
    )


def align(first: Trajectory, second: Trajectory) -> tuple[Trajectory, Trajectory]:
    """Compare two fits of the SAME route and process, including shared time.

    Re-express overlapping motion increments on one partition. A snapshot's
    own process columns only apply on its original grid. This operation
    never averages states or conditions a second time.
    """
    if first.policy.density != second.policy.density:
        raise ValueError("Incompatible process")
    if first.times[-1] <= second.times[0] or second.times[-1] <= first.times[0]:
        return first, second
    times = tuple(sorted(set(first.times) | set(second.times)))
    _, g = _process(times, first.policy.density)
    key = "@motion/" + sha256(repr((first.policy.density, times)).encode()).hexdigest()

    def common(sol: Trajectory) -> Trajectory:
        if sol.joint.size == 1:
            return sol
        ix = {t: i * 2 for i, t in enumerate(times)}
        state = g[[ix[t] + k for t in sol.times for k in (0, 1)]]
        data = np.stack(
            [
                g[ix[r.end.stamp_ns]] - (g[ix[r.start.stamp_ns]] if r.start else 0.0)
                for r in sol.rows
            ]
        )
        factors = {k: v for k, v in sol.joint.factors.items() if not k.startswith("@")}
        factors[key] = state - sol.weights @ data
        return replace(
            sol, joint=Estimate(sol.joint.mean, factors, sol.joint.unresolved)
        )

    return common(first), common(second)


def lap(
    first: Trajectory,
    left: tuple[int, int],
    plane: Estimate,
    second: Trajectory,
    right: tuple[int, int],
    next_plane: Estimate,
    *,
    direction: int,
) -> Estimate:
    """Seconds between two confirmed same-direction, unwrapped crossings.

    The caller supplies the same physical target advanced by a signed
    route length, sharing its geometry factors, and confirms association.
    Integer epochs avoid subtracting two large floating timestamps.
    """
    if (
        direction not in (-1, 1)
        or left[1] > right[0]
        or direction * (next_plane.mean[0] - plane.mean[0]) <= 0
    ):
        raise ValueError("Invalid crossing order")
    a, b = align(first, second)
    t = a.passage(*left, plane, direction=direction)
    u = b.passage(*right, next_plane, direction=direction)
    interval = difference(u, t)
    interval.mean += _seconds(a.times[0], b.times[0]).mean
    return interval
