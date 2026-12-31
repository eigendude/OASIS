################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Full-rank residual conditioning for a validated, continuous window.

The original diffuse QR/SVD solver remains the arbiter of numerical rank,
singular constraints and marginal decisions. Only the inner product space
of residual contrasts is small. Outputs still use the original latent basis.
"""

from __future__ import annotations

from hashlib import sha256

import numpy as np

from .factors import Estimate
from .rail import Track
from .smoothing import Trajectory
from .smoothing import _columns
from .smoothing import _process
from .smoothing import fit
from .travel import Policy
from .travel import Reading


def supported(observations: list[Reading], policy: Policy) -> Trajectory:
    """Called only after Window._supported, including expiry and gap checks."""
    if len(observations) > 2:
        try:
            candidate = _full_rank(observations, policy)
            if candidate is not None:
                return candidate
        except (np.linalg.LinAlgError, FloatingPointError):
            pass
    return fit(observations, policy)


def _full_rank(observations: list[Reading], policy: Policy) -> Trajectory | None:
    rows = tuple(sorted(observations, key=lambda r: (r.end.stamp_ns, r.key)))
    times = tuple(sorted({t.stamp_ns for r in rows for t in r.endpoints}))
    if len(times) < 2:
        return None
    d, basis = _process(times, policy.density)
    index = {t: i * 2 for i, t in enumerate(times)}
    m = len(rows)
    y = np.array([r.metres for r in rows])
    columns = _columns(rows)
    width = max(c.stop for c in columns.values())
    key = sha256(repr((policy.density, times)).encode()).hexdigest()
    columns["@motion/" + key] = slice(width, width + basis.shape[1])
    # Exploit the one or two nonzeros of each row of H. Only the process
    # block has a nonzero G. No dense H or leading zero pad is required.
    static = np.zeros((m, width + basis.shape[1]))
    x = np.empty((m, 2))
    clock: list[tuple[int, int, int, float]] = []
    unknown: set[str] = {"conditional acceleration process"}
    for i, row in enumerate(rows):
        unknown.update(row.unresolved)
        for name, values in row.factors.items():
            static[i, columns[name]] = values
        end = index[row.end.stamp_ns]
        x[i] = d[end]
        static[i, width:] = -basis[end]
        if row.start:
            start = index[row.start.stamp_ns]
            x[i] -= d[start]
            static[i, width:] += basis[start]
        for endpoint in row.endpoints:
            unknown.update(endpoint.timing_unresolved)
            j = index[endpoint.stamp_ns] + 1
            sign = -1.0 if endpoint is row.end else 1.0
            for name, values in endpoint.clock.items():
                offset = columns[name].start
                for k, value in enumerate(values):
                    clock.append((i, offset + k, j, sign * value))
    ci, cj, velocity, scale = zip(*clock) if clock else ((), (), (), ())
    rr = np.asarray(ci, dtype=np.intp)
    cc = np.asarray(cj, dtype=np.intp)
    vv = np.asarray(velocity, dtype=np.intp)
    delta = np.asarray(scale)
    # The geometry of the constant-velocity nullspace is clock-independent
    q, u = np.linalg.qr(x, mode="complete")
    if np.linalg.cond(u[:2]) > 1e6:
        return None
    base = d @ np.linalg.solve(u[:2], q[:, :2].T)
    n = q[:, 2:].T
    rank = m - 2
    state = np.zeros(len(d))
    r = np.empty_like(static)
    for _ in range(10):
        np.copyto(r, static)
        # Several endpoints can refer to the very same clock column
        np.add.at(r, (rr, cc), delta * state[vv])
        a = n @ r
        spectrum, vectors = np.linalg.eigh(a @ a.T)
        # Never infer numerical rank from a squared spectrum. Require a
        # well-separated positive minimum (condition of A below 1000)
        # and margin above roundoff including cancellation in N R.
        if not (
            spectrum[0]
            > max(
                1e-6 * spectrum[-1],
                64 * np.finfo(float).eps * max(r.shape) * np.vdot(r, r),
            )
        ):
            return None
        white = (vectors.T @ n) / np.sqrt(spectrum)[:, None]
        innovations = white @ y
        # (base R + G) R' W' W. Compute against the narrow residual block.
        cross = base @ (r @ a.T) + basis @ a[:, width:].T
        gain = base - ((cross @ vectors) / np.sqrt(spectrum)) @ white
        updated = gain @ y
        if not clock or np.allclose(updated, state, atol=1e-11, rtol=1e-9):
            break
        state = updated
    else:
        return None
    nis = float(innovations @ innovations)
    # Hand borderline and failed decisions to the unchanged reference
    if not nis < policy.max_standardized**2 * rank * (1 - 1e-7):
        return None
    factors = gain @ r
    factors[:, width:] += basis
    result = Estimate(
        updated,
        {name: factors[:, c] for name, c in columns.items()},
        frozenset(unknown),
    )
    anchor = max(r.end.stamp_ns for r in rows if r.start is None)
    return Trajectory(rows, times, result, nis, rank, anchor, times[-1], policy, gain)


def terminal(solution: Trajectory, now: int) -> tuple[Estimate, np.ndarray]:
    """Current marginal from a guarded solve, without appending history."""
    mean = solution.joint.mean[-2:]
    weights = solution.weights[-2:]
    factors = {k: a[-2:] for k, a in solution.joint.factors.items()}
    if now > solution.observed_ns:
        d, g = _process((solution.observed_ns, now), solution.policy.density)
        f = d[2:]
        mean = f @ mean
        weights = f @ weights
        factors = {k: f @ a for k, a in factors.items()}
        key = sha256(
            repr((solution.policy.density, solution.times, (now,))).encode()
        ).hexdigest()
        factors["@forecast/" + key] = g[2:]
    return Estimate(mean, factors, solution.joint.unresolved), weights


def body(track: Track, state: Estimate, wheelbase: Estimate) -> Estimate:
    """Differentiate both axles once in s, then expand the signed columns."""
    name = "@body/chainage"
    if name in wheelbase.factors or any(
        name in v.factors
        for group in (track.contacts, track.slopes, track.banks)
        for v in group
    ):
        return track.body(state.select([0]), wheelbase)
    s = Estimate(state.mean[:1], {name: np.ones((1, 1))}, state.unresolved)
    pose = track.body(s, wheelbase)
    derivative = pose.factors.pop(name)
    for key, a in state.factors.items():
        term = derivative * a[0]
        if key in pose.factors:
            if term.shape != pose.factors[key].shape:
                raise ValueError("Inconsistent factor columns")
            term += pose.factors[key]
        pose.factors[key] = term
    return Estimate(pose.mean, pose.factors, pose.unresolved)
