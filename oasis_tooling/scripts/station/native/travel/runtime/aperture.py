# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Fixed private monitor layout for the 2L.16 v3 reference geometry."""

from __future__ import annotations

import ctypes
import time
from typing import Any

import cv2 as cv
import numpy as np


def clock() -> int:
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


class Heads:
    def __init__(self, original: Any, worker: ctypes.CDLL, cdf: np.ndarray) -> None:
        self.kernel = worker.station_heads
        self.kernel.argtypes = [ctypes.c_void_p] * 5
        self.kernel.restype = None
        if not cv.__version__.startswith("5.1."):
            raise ValueError("unverified OpenCV interpolation")
        self.original = original
        r = original
        self.model = np.ascontiguousarray(
            np.concatenate(
                [
                    np.rint(r.center)[:, :, None],
                    r.half[:, :, None],
                    np.broadcast_to(np.array(r.widths)[:, 1, None, None], (2, 59, 1)),
                    r.joint[:, :, None],
                    r.exp - r.center[:, :, None],
                    r.maps[1][1].reshape(2, 59, 15, 19)[:, :, :, 9] * 32,
                    r.weights,
                ],
                axis=2,
            ),
            "d",
        )
        if self.model.shape != (2, 59, 41) or not np.isfinite(self.model).all():
            raise ValueError("invalid calibrated model")
        self.out = np.empty((2, 59), "d")
        self.keep = np.ones(59, "u1")
        self.table = np.ascontiguousarray(cdf, "d")
        if self.table.shape != (163841,) or not np.isfinite(self.table).all():
            raise ValueError("invalid CDF")
        self.cost = 0
        self.values: np.ndarray | None = None

    def __getattr__(self, name: str) -> Any:
        return getattr(self.original, name)

    def __call__(self, y: np.ndarray, indices: np.ndarray | None = None) -> np.ndarray:
        if not y.flags.c_contiguous or y.dtype != np.uint8 or y.shape != (480, 640):
            raise ValueError("invalid packed luma")
        start = clock()
        self.keep[:] = 1 if indices is None else indices
        self.kernel(
            y.ctypes.data,
            self.model.ctypes.data,
            self.table.ctypes.data,
            self.keep.ctypes.data,
            self.out.ctypes.data,
        )
        self.cost = clock() - start
        self.values = self.out
        return self.out


class Bands:
    def __init__(self) -> None:
        self.ycc = np.empty((222, 640, 3), np.uint8)
        self.u = np.empty((222, 640), np.uint8)
        self.v = np.empty_like(self.u)
        self.out = np.zeros((480, 640, 3), np.uint8)

    def convert(self, im: np.ndarray) -> np.ndarray:
        if im.shape != (461056,) or im.dtype != np.uint8 or not im.flags.c_contiguous:
            raise ValueError("invalid packed aperture")
        y = im[256:307456].reshape(480, 640)
        u, v = im[307456:].reshape(2, 240, 320)
        for src, dst in [(v, self.v), (u, self.u)]:
            cv.resize(src[85:196], (640, 222), dst=dst, interpolation=cv.INTER_NEAREST)
        cv.merge([y[170:392], self.v, self.u], dst=self.ycc)
        cv.cvtColor(self.ycc, cv.COLOR_YCrCb2BGR, dst=self.out[170:392])
        if np.ptp(cv.cvtColor(self.out[170:391], cv.COLOR_BGR2GRAY)) < 20:
            raise ValueError("unresolved visibility range")
        return self.out


def monitor(
    rail: Any, worker: ctypes.CDLL, spec: dict[str, Any], lock: Any, ref: dict[str, Any]
) -> Any:
    check = rail.Monitor(spec, lock, ref)
    check.reader = Heads(check.reader, worker, rail._CDF)
    for p in (check.wall.uv, check.wall.anchor):
        if not ((p >= [185, 57]).all() and (p < [455, 149]).all()):
            raise ValueError("print outside verified band")
    uv = rail.project(spec, check.t, [[x, 168, 12.8] for x in range(32, 385, 32)])
    if (
        uv[:, 1].min() < 199
        or uv[:, 1].max() >= 419
        or check.far.min() < 174
        or check.far.max() >= 380
    ):
        raise ValueError("support outside verified band")
    return check
