# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Single-consumer diagnostic. Read views expire at the next measurement."""

from __future__ import annotations

import ctypes as C
from collections.abc import Callable
from collections.abc import Sequence
from typing import Any

import cv2 as cv
import numpy as np
from geometry import MODES
from geometry import Geometry
from geometry import U
from geometry import X


def bind(lib: C.CDLL) -> C.CDLL:
    P, I, tick, B = C.c_void_p, C.c_int, C.c_int64, C.c_bool
    for name, ret, args in [
        ("rail_open", P, [P, P]),
        ("rail_close", None, [P]),
        ("rail_cut", None, [P]),
        ("rail_measure", B, [P, P, P, B, P]),
        ("rail_fit", I, [P, P, P, I, P, P, P]),
        ("station_mail_size", tick, []),
        ("station_mail_init", None, [P]),
        ("station_stage", I, [P, P, P, I, I, tick]),
        ("station_publish", B, [P]),
        ("station_take", P, [P]),
        ("station_release", None, [P]),
        ("station_current", B, [P, tick]),
        ("station_gap", None, [P]),
        ("station_retire", None, [P]),
    ]:
        f = getattr(lib, name)
        f.argtypes, f.restype = args, ret
    return lib


def consecutive(p: Sequence[int] | None, e: Sequence[int]) -> bool:
    return bool(
        p
        and p[:2] == e[:2]
        and p[9:24] == e[9:24]
        and p[24:26] == e[24:26]
        and p[28] == e[28]
        and all(p[j] + 1 == e[j] for j in (2, 31))
        and all(500 * e[9] < e[j] - p[j] < 1500 * e[9] for j in (3, 4))
        and all(p[j] < e[j] for j in (5, 6, 7))
    )


class Solver:
    def __init__(self, lib: C.CDLL, g: Geometry) -> None:
        self.lib, self.g = lib, g
        self.q = np.empty(9)
        self.res = np.empty(142)
        self.report = np.empty(4)
        self.synthetic_profiles = False
        self.role = np.zeros(142, "u1")
        self.tie_role = np.repeat(np.tile([1, 2], 6), 2)
        # Only bank requires head training. Keep the other four of five
        # columns per head independent. Adjacent seam windows never train.
        self.sample = np.tile(np.arange(59) % 5 == 2, 2)

    def solve(self, z: np.ndarray, visible: np.ndarray, mode: str) -> bool:
        if z.shape != (142,) or z.dtype != np.float64 or not z.flags.c_contiguous:
            raise ValueError("design input")
        r = self.role
        r[:24] = self.tie_role
        r[24:] = 2
        if mode == "bank":
            if not self.synthetic_profiles:
                raise ValueError("all physical head observations are reserved")
            r[24:][self.sample] = 1
        r[~visible] = 0
        ok = self.lib.rail_fit(
            self.g.H.ctypes.data,
            z.ctypes.data,
            r.ctypes.data,
            MODES[mode],
            self.q.ctypes.data,
            self.res.ctypes.data,
            self.report.ctypes.data,
        )
        return bool(ok)


def norm(x: np.ndarray) -> np.ndarray:
    return np.sqrt(np.sum(x * x, axis=-1))


def valid(p: np.ndarray) -> bool:
    return bool(
        np.isfinite(p).all()
        and (p[..., 3:5] > 0).all()
        and (p[..., 2] <= 2).all()
        and (norm(p[..., :2]) <= 2).all()
    )


def corners(w: Any, y: np.ndarray) -> np.ndarray:
    return cv.cornerSubPix(y, w.uv.copy(), (9, 9), (-1, -1), (3, 30, 0.001))


class Reader:
    def __init__(
        self,
        lib: C.CDLL,
        track: Any,
        aperture: Any,
        base: dict[str, Any],
        lock: Any,
        reference: dict[str, Any],
        witness_y: np.ndarray,
    ) -> None:
        self.lib, self.track, self.lock = lib, track, lock
        self.fixed = aperture.monitor(track, lib, base, lock, reference)
        self.bands = aperture.Bands()
        self.g = g = Geometry(base, lock, track.project)
        self.anchor = corners(self.fixed.wall, witness_y)
        self.solver = Solver(lib, g)
        head = self.fixed.reader
        self.seams = np.argwhere(head.joint)
        self.solver.sample &= ~head.joint.ravel()
        # A seam profile spans more than a regular head. Prevent overlap
        # between held seam apertures and any training column.
        for i, j in self.seams:
            self.solver.sample.reshape(2, -1)[
                i, abs(U - U[j]) <= 3 + head.radius[i, j]
            ] = False
        self.raw = np.empty((12, 3, 6))
        self.keep = np.zeros(12, "u1")
        self.visible = np.zeros(142, bool)
        self.z = np.empty(142)
        self.last: tuple[int, ...] | None = None
        self.maxstamp = 0
        self.handle = lib.rail_open(self.fixed.ref.ctypes.data, g.uv0.ctypes.data)
        if not self.handle:
            raise ValueError("binding outside staged band")

    def close(self) -> None:
        self.lib.rail_close(self.handle)
        self.handle = None

    def cut(self) -> None:
        self.last = None
        self.lib.rail_cut(self.handle)

    def frame(
        self,
        e: tuple[int, ...],
        y: np.ndarray,
        color: np.ndarray,
        mark: Callable[[str], None] | None = None,
    ) -> bool:
        if (
            not self.handle
            or not y.flags.c_contiguous
            or y.shape != (480, 640)
            or y.dtype != np.uint8
        ):
            self.cut()
            raise ValueError("luma")
        self.reasons: list[str] = []
        self.adjacent = consecutive(self.last, e)
        before = self.keep.copy()
        if not self.adjacent:
            self.cut()
        if (
            not self.lock.accepts_stamp(e[4], e[1])
            or e[4] <= self.maxstamp
            or not (0 < e[3] <= e[5] <= e[6] <= e[7] < e[3] + 100000000)
        ):
            self.reasons.append("source")
        self.maxstamp = max(e[4], self.maxstamp)
        w = self.fixed.wall
        self.wall = w.measure(y)
        self.grid = corners(w, y) - self.anchor
        self.shift = np.median(self.grid, axis=0)
        if not self.wall.valid:
            self.reasons.append("wall")
        if mark:
            mark("print")
        self.mask = m = self.track.visibility(color, self.fixed.far)
        left, right = m.ends
        u = self.g.uv0[:, 0]
        self.keep[:] = m.known & ((u + 28 < left) | (u - 28 > right))
        k = self.keep.astype(bool)
        if not m.known or k.sum() < 3 or np.ptp(X[k]) < 64:
            self.reasons.append("support")
        self.visible[:24] = k.repeat(2)
        if mark:
            mark("mask")
        if not self.lib.rail_measure(
            self.handle,
            y.ctypes.data,
            self.keep.ctypes.data,
            self.adjacent,
            self.raw.ctypes.data,
        ):
            self.cut()
            raise ValueError("matcher")
        if mark:
            mark("match")
        if not valid(self.raw[k, :2]):
            self.reasons.append("correspondence")
        if self.adjacent and not valid(self.raw[k & before.astype(bool), 2]):
            self.reasons.append("temporal")
        if (norm(self.raw[k, :2, :2] - self.g.offset_px[k, None, :]) > 2).any():
            self.reasons.append("relative movement")
        self.z[:24] = (self.raw[:, 0, :2] - self.g.offset_px).ravel()
        h = self.fixed.reader
        keep = self.visible[24:].reshape(2, 59)
        for i in (0, 1):
            keep[i] = [m.state(int(x), i) == "visible" for x in U]
        if not keep.any(1).all():
            self.reasons.append("rail hidden")
        self.overlap = np.zeros_like(keep)
        for i, j in self.seams:
            if (
                keep[i, j]
                and m.state(int(U[j]), int(i), int(h.radius[i, j])) != "visible"
            ):
                self.overlap[i, j] = True
        if self.overlap.any():
            self.reasons.append("aperture occluded")
        if mark:
            mark("quality")
        self.heads = h(y, keep.any(0))
        if mark:
            mark("profiles")
        err = self.heads - self.g.pred
        if not np.isfinite(err[keep]).all():
            self.reasons.append("missing")
        if (abs(err[keep]) > 2).any():
            self.reasons.append("over limit")
        self.z[24:] = err.ravel()
        self.z[24:][self.overlap.ravel()] = np.nan
        self.z -= self.g.A @ self.shift
        self.last = e
        # Retain measured diagnostics even for a withdrawal. Never carry
        # failed optical support into the next temporal correspondence.
        if self.reasons:
            self.cut()
        return not self.reasons


def assess(
    solver: Solver,
    z: np.ndarray,
    visible: np.ndarray,
    mode: str,
    alternate: np.ndarray | None = None,
) -> dict[str, Any]:
    """Return a diagnostic, never an operating registration or acceptance."""
    if visible.shape != (142,) or visible.dtype != np.bool_:
        raise ValueError("mask")
    ok = solver.solve(z, visible, mode)
    role = solver.role
    seen = visible[:24:2]
    fit = role[:24:2] == 1
    held = role[:24:2] == 2
    unsupported = []
    if seen.sum() < 3 or np.ptp(X[seen]) < 64 or fit.sum() < 2 or np.ptp(X[fit]) < 64:
        unsupported.append("support")
    if not held.any() or not (role[24:].reshape(2, 59) == 2).any(1).all():
        unsupported.append("holdout")
    if not ok:
        return dict(
            q=None,
            issues=unsupported
            + ["unavailable" if not np.isfinite(z[visible]).all() else "rank"],
            report=solver.report.copy(),
        )
    if solver.report[0] <= MODES[mode].bit_count():
        unsupported.append("saturated")

    def check(r: np.ndarray) -> float:
        return max(
            norm(r[:24].reshape(12, 2)[seen]).max(initial=0),
            abs(r[24:][visible[24:]]).max(initial=0),
        )

    if check(solver.res) > 2:
        unsupported.append("residual")
    if alternate is not None:
        r = alternate - solver.g.H @ solver.q
        if not np.isfinite(r[visible]).all() or check(r) > 2:
            unsupported.append("second matcher")
    return dict(q=solver.q.copy(), issues=unsupported, report=solver.report.copy())


def support(x_m: float | None, visible: np.ndarray) -> dict[str, Any]:
    """Coverage of visible sleeper centres. Interpolation alone is no witness."""
    sites = X[visible[:24:2]] * 0.001
    if not len(sites):
        return dict(extent_m=None, nearest_m=None, extrapolation_m=None, gap_m=None)
    return dict(
        extent_m=[sites[0], sites[-1]],
        nearest_m=None if x_m is None else min(abs(sites - x_m)),
        extrapolation_m=(
            None if x_m is None else max(0.0, sites[0] - x_m, x_m - sites[-1])
        ),
        gap_m=max(np.diff(sites), default=None),
    )


class Interval:
    """Pair independently supported diagnostic endpoints, never fill a hole."""

    def __init__(self) -> None:
        self.previous: tuple[str, tuple[int, ...], str, np.ndarray, int] | None = None

    def observe(
        self,
        key: str,
        e: tuple[int, ...],
        epoch: str,
        endpoint: np.ndarray | None,
        issues: Sequence[str] | bool,
        use: int,
        expiry: int,
    ) -> dict[str, Any] | None:
        prev, self.previous = self.previous, None
        if (
            issues
            or endpoint is None
            or not e[4] <= use < expiry
            or not np.isfinite(endpoint).all()
        ):
            return None
        self.previous = (key, e, epoch, endpoint.copy(), expiry)
        if (
            prev is None
            or prev[2] != epoch
            or use >= prev[4]
            or not consecutive(prev[1], e)
        ):
            return None
        return dict(original=prev[0], current=key, delta_m=endpoint - prev[3])
