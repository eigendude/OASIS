################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Calibrated panel references and registration. Distances are mm."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import cv2 as cv
import numpy as np

from .coordinates import BASE_FRAME
from .coordinates import DATUM
from .coordinates import T0_FROM_LEVEL
from .coordinates import calibration
from .coordinates import rigid
from .landmarks import Key
from .landmarks import Layout
from .landmarks import key
from .landmarks import original
from .landmarks import resolve
from .tag_pose import register
from .track import Track


# Maximum whole-print residual on the rectified Falcon grid.
_PRINT_PX: float = 5.0


def transform(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def project(camera: np.ndarray, k: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Project points into a rectified pinhole camera."""
    uvw: np.ndarray = transform(camera, points) @ k.T
    return uvw[:, :2] / uvw[:, 2:]


def camera_pose(
    tags: np.ndarray,
    quads: dict[int, np.ndarray],
    k: np.ndarray,
    trace: dict[str, Any] | None = None,
    layout: Layout | None = None,
) -> np.ndarray | None:
    """Fit optical-from-world from distinct complete tag quads in one exposure."""
    ids: list[int] = [i for i in quads if 0 <= i < len(tags)]
    if not ids or any(np.shape(quads[i]) != (4, 2) for i in ids):
        return None
    uv: np.ndarray = np.stack([quads[i] for i in ids])
    planes: np.ndarray = np.empty((0, 4))
    cov: np.ndarray | None = None
    if layout is not None:
        planes = np.array([[0.0, 1.0, 0.0, 0.0]])
        if layout.w1_plane is not None:
            planes = np.vstack([planes, layout.w1_plane])
        if layout.poses is not None:
            index: list[int] = [6 * i + j for i in ids for j in range(6)]
            cov = layout.poses[np.ix_(index, index)]
    camera: np.ndarray | None = register(
        tags[ids], uv, k, cov, planes, _PRINT_PX, trace
    )
    if trace is not None and camera is not None:
        error: np.ndarray = (
            project(camera, k, tags[ids].reshape(-1, 3)).reshape(uv.shape) - uv
        )
        trace.update(
            ids=ids,
            inliers=np.max(np.linalg.norm(error, axis=2), axis=1) <= _PRINT_PX,
            corner_error_px=error,
        )
    return camera


def _grid(side: bool, margin: int) -> np.ndarray:
    # Survey crops start at 157 mm along the side or 15 mm across the end,
    # at 118 mm height. Both are sampled at two pixels per millimeter
    start: int = 157 if side else 15
    stop: int = 1 if side else -15
    u, v = np.meshgrid(
        np.arange(start + margin, stop - margin, -0.5), np.arange(118, 41, -0.5)
    )
    return _panel(u.ravel(), v.ravel(), side)


def _panel(u: np.ndarray, v: np.ndarray, side: bool) -> np.ndarray:
    # Visible wall at two studs from center. Rear wall 1 mm behind axle
    if side:
        return np.column_stack((u, np.full_like(u, 16), v))
    return np.column_stack((-np.ones_like(u), u, v))


def _sample(red: np.ndarray, uv: np.ndarray) -> np.ndarray:
    return cv.remap(
        red, uv.astype(np.float32).reshape(154, -1, 2), None, cv.INTER_LINEAR
    )


def _score(image: np.ndarray, reference: np.ndarray) -> float:
    return float(cv.matchTemplate(image, reference, cv.TM_CCOEFF_NORMED)[0, 0])


def _detail(image: np.ndarray) -> np.ndarray:
    # Remove horizontal stripes so the door and grab rails determine travel
    return (image - image.mean(axis=1, keepdims=True)).astype(np.float32)


class Registration:
    """Surveyed tag corners and two fixed appearance references at J1."""

    def __init__(self, path: Path, track: Track) -> None:
        survey: dict[str, np.ndarray] = calibration(path, "boxcar", track.from_survey)
        custom: str = os.environ.get("OASIS_LANDMARKS", "")
        layout: Layout
        self.map_path: Path = Path(custom) if custom else path.with_name("room.json")
        if custom:
            fs: cv.FileStorage = cv.FileStorage(custom, cv.FILE_STORAGE_READ)
            try:
                if (
                    fs.getNode("format").string() != "oasis.landmarks/1"
                    or fs.getNode("frame").string() != BASE_FRAME
                    or fs.getNode("datum").string() != DATUM
                ):
                    raise ValueError("Incompatible landmark map")
                layout = Layout.read(fs)
            finally:
                fs.release()
        else:
            path_config: Path = path.with_name("room.json")
            if not path_config.exists():
                path_config = Path(__file__).resolve().parents[2] / "config/room.json"
            self.map_path = path_config
            layout = resolve(json.loads(path_config.read_text()), original(survey))
        self.layout: Layout = layout
        self.records: list[dict[str, Any]] = layout.records
        self.slots: dict[Key, int] = {
            key(t["family"], t["id"]): i
            for i, t in enumerate(layout.records)
            if t["valid"] and t["reference"]
        }
        self.optical_tags: np.ndarray = layout.optical * 1000
        self.tags: np.ndarray = layout.physical * 1000
        self.side: np.ndarray = survey["side"]
        self.end: np.ndarray = survey["end"]
        self.station_k: np.ndarray = survey["station_k"]
        self.station_d: np.ndarray = survey["station_d"]
        self.station: np.ndarray = rigid(survey["station"])
        # The central side template is measured on the original level J1 grid.
        e: np.ndarray = self.station @ T0_FROM_LEVEL
        # Side coordinates in mm, in the same pixel order as the reference
        self.side_xyz: np.ndarray = _grid(True, 0).reshape(*self.side.shape, 3)
        # High-resolution search where the full side fits near J1
        self.margin: int = 55
        self.side_uv: np.ndarray = cv.projectPoints(
            _grid(True, self.margin),
            cv.Rodrigues(e[:3, :3])[0],
            e[:3, 3],
            self.station_k,
            self.station_d,
        )[0][:, 0]
        # Subsample in both directions for a bank of candidate end panels
        self.end_xyz: np.ndarray = (
            _grid(False, 0).reshape(154, -1, 3)[::4, ::4].reshape(-1, 3)
        )
        self.end = self.end[::4, ::4]

    def locate(
        self, red: np.ndarray, trace: dict[str, Any] | None = None
    ) -> float | None:
        """Find a complete side panel in a raw 640 by 480 Station exposure."""
        if red.shape != (480, 640):
            return None
        strip: np.ndarray = _sample(red, self.side_uv)
        corr: np.ndarray = cv.matchTemplate(strip, self.side, cv.TM_CCOEFF_NORMED)[0]
        shift: int = int(np.argmax(corr))
        crop: np.ndarray = strip[:, shift : shift + self.side.shape[1]]
        if trace is not None:
            # Keep the central attempt even if the wider search succeeds
            second: int = int(
                np.argmax(
                    np.where(np.abs(np.arange(len(corr)) - shift) > 32, corr, -np.inf)
                )
            )
            trace.update(
                central_score=corr[shift],
                central_detail=_score(_detail(crop), _detail(self.side)),
                central_j1_mm=self.margin - shift * 0.5,
                central_competitor_j1_mm=self.margin - second * 0.5,
                central_competitor_score=corr[second],
            )
        # Reject stripe-only matches and loss of either end of the side panel
        if corr[shift] < 0.70 or _score(_detail(crop), _detail(self.side)) < 0.43:
            return None
        if (
            min(
                _score(a, b)
                for a, b in zip(np.hsplit(crop, 2), np.hsplit(self.side, 2))
            )
            < 0.60
        ):
            return None
        return self.margin - shift * 0.5

    def end_score(self, red: np.ndarray, uv: np.ndarray) -> np.ndarray:
        """Match the distinctive red and black rear markings near Station."""
        crops: np.ndarray = cv.remap(
            red,
            uv.astype(np.float32).reshape(-1, self.end.shape[1], 2),
            None,
            cv.INTER_LINEAR,
        ).reshape(-1, *self.end.shape)
        detail: np.ndarray = _detail(self.end)
        return np.array(
            [
                _score(crop, self.end) if _score(_detail(crop), detail) > 0.2 else 0.0
                for crop in crops
            ]
        )

    def fit(
        self,
        quads: dict[Key, np.ndarray],
        k: np.ndarray,
        trace: dict[str, Any] | None = None,
    ) -> np.ndarray | None:
        """Resolve detector identities before indexing compact calibration arrays."""
        corners: dict[int, np.ndarray] = {}
        for identity, quad in quads.items():
            slot: int | None = self.slots.get(key(*identity))
            if slot is not None:
                if slot in corners:
                    return None
                corners[slot] = quad
        result: np.ndarray | None = camera_pose(
            self.optical_tags, corners, k, trace, self.layout
        )
        if trace is not None and "ids" in trace:
            trace["families"] = [self.records[i]["family"] for i in trace["ids"]]
            trace["ids"] = [self.records[i]["id"] for i in trace["ids"]]
        return result
