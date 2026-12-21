################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local quadratic fit for direct Station observations, independent of drive."""

from __future__ import annotations

from collections import deque
from math import isfinite
from typing import Any

import numpy as np

from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


class Optical:
    """Rolling rear coordinate in metres. A gap breaks the entire fit."""

    def __init__(self) -> None:
        self.frames: deque[tuple[int, float]] = deque(maxlen=5)

    def observe(self, ns: int, rear_m: float | None, now_ns: int) -> dict[str, Any]:
        result: dict[str, Any] = {
            "ns": ns,
            "kind": "station",
            "age_s": (now_ns - ns) / 1e9,
        }
        if (
            not 0 < ns <= now_ns
            or now_ns - ns > 250_000_000
            or (self.frames and ns <= self.frames[-1][0])
        ):
            self.frames.clear()
            return dict(result, quality="timing")
        if rear_m is None or not isfinite(rear_m):
            self.frames.clear()
            return dict(result, quality="missing")
        if self.frames and ns - self.frames[-1][0] > 200_000_000:
            self.frames.clear()
        self.frames.append((ns, rear_m))
        result.update(rear_m=rear_m, n=len(self.frames), since_ns=self.frames[0][0])
        if len(self.frames) < 5:
            return dict(result, quality="startup")
        t: np.ndarray = np.array([(stamp - ns) / 1e9 for stamp, _ in self.frames])
        y: np.ndarray = np.array([x for _, x in self.frames])
        # One half gives acceleration directly. Use the same design for
        # the estimate and covariance of the shared position observations.
        design: np.ndarray = np.column_stack((np.ones_like(t), t, t * t / 2))
        try:
            transform: np.ndarray = np.linalg.pinv(design, rcond=1e-9)
        except np.linalg.LinAlgError:
            return dict(result, quality="singular")
        if np.max(np.abs(transform @ design - np.eye(3))) > 1e-6:
            return dict(result, quality="singular")
        fit: np.ndarray = transform @ y
        residual: np.ndarray = y - design @ fit
        # Five independent localization errors conditional on the model,
        # three coefficients. Registration and clock bias stay unknown.
        variance: float = float(residual @ residual) / 2
        cov: np.ndarray = variance * (transform @ transform.T)
        return dict(
            result,
            quality="conditional" if variance > 0 and np.ptp(y) > 0 else "unresolved",
            state=fit.tolist(),
            cov=cov.ravel().tolist() if variance > 0 and np.ptp(y) > 0 else None,
        )


Row = dict[str, Any]


def trajectory(frames: list[Sample[View]]) -> list[Row]:
    """Adjacent observed secants, mm and seconds. Carry the spatial noise."""
    views: dict[float, View] = {}
    for f in frames:
        if (
            f.done is not None
            and 0 <= f.source <= f.received <= f.done
            and views.setdefault(f.source, f.value) != f.value
        ):
            views[f.source] = View(None, None)
    points: list[Row] = []
    prev: Row = {}
    for t, v in sorted(views.items()):
        if v.rear is None or v.clear is not False:
            prev = {}
            continue
        point: Row = {"time": t, "rear": v.rear}
        if prev and (dt := t - prev["time"]) <= FRAME_GAP:
            point.update(
                velocity=(prev["rear"] - v.rear) / dt,
                v_radius=2 * NOISE_MM / dt,
                mid=t - dt / 2,
            )
            if "mid" in prev:
                span: float = point["mid"] - prev["mid"]
                point.update(
                    acceleration=(point["velocity"] - prev["velocity"]) / span,
                    a_radius=(point["v_radius"] + prev["v_radius"]) / span,
                )
        points.append(point)
        prev = point
    return points
