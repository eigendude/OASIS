# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline fixed projection of the two straight running heads in Station.

The sleeper solution still determines track placement. Neither the depth of
a rail nor a wheel coordinate is inferred from a vertical pixel residual.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2 as cv
import numpy as np

from oasis_control.measurement.station_identity import PrintKey


@dataclass(frozen=True)
class RunningHeads:
    """Frozen far/near rows in sensor pixels, bound to one placement and epoch."""

    key: PrintKey
    placement: str
    stamps_ns: tuple[int, ...]
    rows: tuple[tuple[float, ...], ...]

    def predict(self, key: PrintKey, placement: str, ns: int) -> np.ndarray:
        """Caller separately enforces visibility, sequence and retirement."""
        if (
            key != self.key
            or placement != self.placement
            or type(ns) is not int
            or ns <= self.stamps_ns[-1]
        ):
            raise ValueError("unbound running heads")
        return np.asarray(self.rows)


# Sensor columns from the physical training plan, interleaved with witnesses
COLUMNS: tuple[int, ...] = tuple(range(32, 613, 10))
TRAIN: tuple[int, ...] = (
    32,
    42,
    52,
    152,
    162,
    172,
    182,
    192,
    282,
    292,
    302,
    312,
    322,
    332,
    342,
    352,
    362,
    372,
    382,
    592,
    602,
    612,
)


def joint_apertures(shoulders_px: np.ndarray) -> np.ndarray:
    """Projected ends of the two staggered breaks per joint, far then near."""
    if shoulders_px.shape != (2, 3, 2) or not np.isfinite(shoulders_px).all():
        raise ValueError("missing joint geometry")
    lo: np.ndarray = np.rint(shoulders_px.min(axis=2))[:, :, None]
    hi: np.ndarray = np.rint(shoulders_px.max(axis=2))[:, :, None]
    x: np.ndarray = np.asarray(COLUMNS)
    # Any overlap with the seven-column aperture calls for the full stud
    return ((lo - 3 <= x) & (x <= hi + 3)).any(axis=1)


def freeze_heads(
    key: PrintKey,
    placement: str,
    stamps_ns: tuple[int, ...],
    camera: np.ndarray,
    distortion: np.ndarray,
    guide_px: np.ndarray,
    train_px: np.ndarray,
    contrast: np.ndarray,
) -> RunningHeads:
    """Use only nine predesignated clear frames at the 22 fit columns.

    The caller verifies the full wall witness, clear conditions and the
    optical identities. The guide seeds inverse distortion only. No seam,
    downstream validation exposure or local image offset can adjust the fit.
    """
    key.check()
    if (
        not placement
        or len(stamps_ns) != 9
        or any(type(t) is not int or t <= 0 for t in stamps_ns)
        or any(b <= a for a, b in zip(stamps_ns, stamps_ns[1:]))
    ):
        raise ValueError("training identity")
    if (
        train_px.shape != (9, 2, len(TRAIN))
        or contrast.shape != train_px.shape
        or guide_px.shape != (2, len(COLUMNS))
        or camera.shape != (3, 3)
        or distortion.shape not in ((4,), (5,), (8,), (12,), (14,))
        or not all(
            np.isfinite(a).all()
            for a in (camera, distortion, train_px, contrast, guide_px)
        )
        or np.min(contrast) < 11
        or np.min(camera.diagonal()[:2]) <= 0
        or not np.all(train_px[:, 0] < train_px[:, 1])
        or train_px.min() < 0
        or train_px.max() >= 480
    ):
        raise ValueError("incomplete running heads")

    def undistort(cols: tuple[int, ...], rows: np.ndarray) -> np.ndarray:
        uv: np.ndarray = np.stack([np.broadcast_to(cols, rows.shape), rows], axis=-1)
        return cv.undistortPoints(
            uv.reshape(-1, 1, 2).astype(float), camera, distortion, P=camera
        ).reshape(2, -1, 2)

    samples: np.ndarray = undistort(TRAIN, np.median(train_px, axis=0))
    pred: np.ndarray = guide_px.astype(float, copy=True)
    for i, uv in enumerate(samples):
        design: np.ndarray = np.column_stack((np.ones(len(uv)), uv[:, 0]))
        coef, _, rank, _ = np.linalg.lstsq(design, uv[:, 1], rcond=None)
        if rank != 2:
            raise ValueError("unobservable line")
        # Re-evaluate rectified X at fixed sensor U. Four fixed-point
        # iterations are checked for convergence below, never on held data
        for _ in range(4):
            x: np.ndarray = undistort(COLUMNS, pred)[i, :, 0]
            rect: np.ndarray = np.column_stack((x, coef[0] + coef[1] * x))
            norm: np.ndarray = (rect - camera[:2, 2]) / camera.diagonal()[:2]
            rays: np.ndarray = np.column_stack((norm, np.ones(len(x))))
            pixels: np.ndarray = cv.projectPoints(
                rays, np.zeros(3), np.zeros(3), camera, distortion
            )[0][:, 0]
            pred[i] = pixels[:, 1]
        # Numerical inverse only, a thousandth of one sensor pixel
        if not np.all(abs(pixels[:, 0] - COLUMNS) < 0.001):
            raise ValueError("inverse distortion")
    if not (np.all(pred[0] < pred[1]) and pred.min() >= 0 and pred.max() < 480):
        raise ValueError("invalid projection")
    return RunningHeads(
        key, placement, stamps_ns, tuple(tuple(row) for row in pred.tolist())
    )


def sleeper_center(residual: np.ndarray) -> np.ndarray:
    """Estimate a sleeper centre at its middle row in distorted sensor pixels.

    Input is the signed midpoint residual of two independently screened
    edges at nine rows spaced two pixels apart. Opposite depths cancel a
    first-order change across the face. An isolated edge cannot vote.
    """
    if residual.ndim < 1 or residual.shape[-1] != 9:
        raise ValueError("nine sleeper rows")
    valid: np.ndarray = np.isfinite(residual)
    both: np.ndarray = valid & valid[..., ::-1]
    # At least the centre and two distinct symmetric radii are needed
    complete: np.ndarray = valid[..., 4] & (both.sum(-1) >= 5)
    safe: np.ndarray = np.where(both, residual, 0.0)
    midpoint: np.ndarray = (safe + safe[..., ::-1]) * 0.5
    # Count each symmetric pair twice for equal weight per original row.
    # Pre-mask empty slices to avoid an undefined median warning
    masked: np.ndarray = np.where(both | ~complete[..., None], midpoint, np.nan)
    return np.where(complete, np.nanmedian(masked, -1), np.nan)
