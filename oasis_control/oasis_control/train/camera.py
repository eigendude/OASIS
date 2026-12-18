################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fast observations for a registered Station view with a stationary camera."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.edge import PANEL_ROW
from oasis_perception.motion.edge import locate
from oasis_perception.motion.geometry import CORNERS
from oasis_perception.motion.geometry import PITCH_MM

from oasis_control.train.observations import View


class Camera:
    def __init__(self, root: Path) -> None:
        self.info: dict[str, Any] = json.loads((root / "intrinsics.json").read_text())
        reg: dict[str, Any] = json.loads((root / "registration.json").read_text())
        full: SideView = SideView.calibrate(
            self.info, cv2.imread(str(root / "full.jpg"))
        )
        tilted: SideView = SideView.calibrate(
            self.info, cv2.imread(str(root / "tilted.jpg")), tilted_from=full
        )
        reference: SideView = replace(
            full, inverse=np.array(reg["tracking_pixel_to_board_right_down"])
        )
        self.view: SideView = reference.registered_tilt(full, tilted)
        self.edge: int | None = None
        # Project all cell centers through the actual optics into raw pixels
        w, h = CORNERS
        points: np.ndarray = np.array(
            [
                tilted.optical_xyz(((x - w / 2) * PITCH_MM, (h / 2 - y) * PITCH_MM, 0))
                for y in range(h + 1)
                for x in range(w + 1)
            ]
        )
        centers: np.ndarray = cv2.projectPoints(
            points,
            np.zeros(3),
            np.zeros(3),
            np.array(self.info["k"]).reshape(3, 3),
            np.array(self.info["d"]),
        )[0]
        # Nine samples per square avoid a single bad pixel or reflection
        offsets: np.ndarray = np.indices((3, 3)).reshape(2, -1).T - 1
        self.grid: np.ndarray = (centers + offsets * 3).astype(np.float32)

    def observe(self, bgr: np.ndarray) -> View:
        cells: np.ndarray = (
            cv2.remap(bgr, self.grid, None, cv2.INTER_LINEAR).max(axis=2).mean(axis=1)
        )
        # Odd row width preserves alternation in flattened order. Use the
        # upper four rows as a lighting reference, never infer a car on a miss
        contrast: np.ndarray = cells[1::2] - cells[:-1:2]
        reference: float = float(np.median(contrast[: 2 * (CORNERS[0] + 1)]))
        if reference < 6:
            return View(None, None)
        clear: bool = bool(np.all(contrast > reference / 4))
        if clear:
            self.edge = None
            return View(None, True)
        registered: np.ndarray = self.view.rectify(bgr)
        if self.edge is not None:
            self.edge = locate(registered, self.edge, verify_end=True)
        if self.edge is None:
            half: int = bgr.shape[1] // 2
            self.edge = locate(registered, half, radius=half, verify_end=True)
        return View(
            (
                self.view.horizontal_mm(self.edge, PANEL_ROW)
                if self.edge is not None
                else None
            ),
            False,
        )
