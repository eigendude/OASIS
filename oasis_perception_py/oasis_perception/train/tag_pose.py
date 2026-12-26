################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Array interface to the shared T0 print solver in oasis_visualization."""

from __future__ import annotations

import ctypes
import os
import sys
from functools import cache
from pathlib import Path
from typing import Any

import numpy as np


@cache
def _solver() -> Any:
    override: str = os.environ.get("OASIS_TAG_LIBRARY", "")
    suffix: str = "dylib" if sys.platform == "darwin" else "so"
    candidates: list[Path] = (
        [Path(override)]
        if override
        else [
            Path(prefix) / "lib" / f"liboasis_tag_pose.{suffix}"
            for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
            if prefix
        ]
    )
    for path in candidates:
        if path.is_file():
            solve: Any = ctypes.CDLL(str(path.resolve())).oasis_tag_pose_v1
            ptr: Any = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
            solve.argtypes = [
                ctypes.c_int,
                ptr,
                ptr,
                ptr,
                ptr,
                ctypes.c_double,
                ctypes.c_int,
                ptr,
                ptr,
                ptr,
                ptr,
            ]
            solve.restype = ctypes.c_int
            return solve
    raise RuntimeError(
        "Source the oasis_visualization install or set OASIS_TAG_LIBRARY"
    )


def register(
    xyz_mm: np.ndarray,
    uv: np.ndarray,
    k: np.ndarray,
    covariance: np.ndarray | None,
    planes: np.ndarray,
    tolerance: float,
    trace: dict[str, Any] | None,
) -> np.ndarray | None:
    """Return optical-from-T0 in mm. Preserve SI posterior and mode counts."""
    n: int = len(xyz_mm)
    if not n or xyz_mm.shape != (n, 4, 3) or uv.shape != (n, 4, 2) or k.shape != (3, 3):
        return None
    if planes.ndim != 2 or planes.shape[1] != 4:
        return None
    cov: np.ndarray = np.zeros((6 * n, 6 * n)) if covariance is None else covariance
    if cov.shape != (6 * n, 6 * n):
        return None
    pose: np.ndarray = np.eye(4)
    posterior: np.ndarray = np.zeros((6, 6))
    modes: np.ndarray = np.zeros(n)
    status: int = _solver()(
        n,
        np.ascontiguousarray(xyz_mm * 0.001, float),
        np.ascontiguousarray(uv, float),
        np.ascontiguousarray(k, float),
        np.ascontiguousarray(cov, float),
        tolerance,
        len(planes),
        np.ascontiguousarray(planes, float),
        pose,
        posterior,
        modes,
    )
    if trace is not None:
        trace.update(status=status, branches=modes)
    if status != 1:
        return None
    if trace is not None:
        trace.update(camera_covariance_si=posterior)
    pose[:3, 3] *= 1000
    return np.linalg.inv(pose)
