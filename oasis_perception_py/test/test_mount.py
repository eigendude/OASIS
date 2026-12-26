################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Verify independent plane factors against room and numerical perturbations."""

import json
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest
from oasis_perception.calibration.mount import Mount
from oasis_perception.spatial import Room
from oasis_perception.spatial import Spec
from oasis_perception.spatial import transform


CONFIG: Path = Path(__file__).resolve().parents[1] / "config" / "room.json"


def test_support() -> None:
    config: Spec = json.loads(CONFIG.read_text())
    room: Room = Room(config)
    spec: Spec
    for spec in config["landmarks"] + [config["checkerboard"]]:
        if not spec.get("survey") or spec["status"] != "confirmed":
            with pytest.raises(ValueError):
                Mount.surveyed(room, spec | {"surface": spec.get("surface", "W0")})
            continue
        support: Mount = Mount.surveyed(room, spec)
        surface: np.ndarray = support.placement.matrix
        pose: np.ndarray = surface @ transform([0.35, 0.51, 0.007], [0, 0, 0.37])
        np.testing.assert_allclose(support.residual(pose, 0.007), 0, atol=1e-14)
        pose = pose @ transform([0, 0, 0], [0.02, -0.03, 0])

        def evaluate(delta: np.ndarray) -> np.ndarray:
            moved: np.ndarray = pose.copy()
            moved[:3, 3] += delta[:3]
            moved[:3, :3] = cv.Rodrigues(delta[3:6])[0] @ pose[:3, :3]
            return support.residual(moved, delta[6])

        # A micrometre or microradian central step on each physical axis
        step: float = 1e-6
        errors: np.ndarray = np.column_stack(
            [(evaluate(d) - evaluate(-d)) / (2 * step) for d in np.eye(7) * step]
        )
        np.testing.assert_allclose(support.jacobian(pose), errors, atol=1e-9)
        assert np.linalg.matrix_rank(errors, tol=1e-8) == 3
