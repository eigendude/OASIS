################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fixed print support for room export and joint optical calibration."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from oasis_perception.spatial import Placement
from oasis_perception.spatial import Room
from oasis_perception.spatial import Spec


@dataclass(frozen=True)
class Mount:
    """Confirmed static support. A plane supplies no in-plane measurements."""

    surface: str  # Parent frame ID, shared by all its prints
    placement: Placement  # T0 from surface in metres, with shared factors

    @classmethod
    def surveyed(cls, room: Room, spec: Spec) -> Mount:
        """Resolve explicit fixed survey membership, never infer it from pose."""
        name: str = spec["surface"]
        placement: Placement | None = room.frame(name)
        if (
            not spec.get("survey")
            or spec.get("status") != "confirmed"
            or not placement
            or not placement.reference
            or (name != "W0" and name not in room.surfaces)
        ):
            raise ValueError("Only confirmed static survey mounts may be constrained")
        return cls(name, placement)

    def residual(self, pose: np.ndarray, offset_m: float = 0.0) -> np.ndarray:
        """Signed centre distance (m) and normal difference (T0 unit vector).

        Positive distance points into the room. offset_m is one shared
        displacement along the inward normal or a measured paper standoff.
        Weight once per sheet. Keep surface displacement common across views.
        """
        frame: np.ndarray = self.placement.matrix
        normal: np.ndarray = frame[:3, 2]
        distance: float = normal @ (pose[:3, 3] - frame[:3, 3])
        return np.r_[distance - offset_m, pose[:3, 2] - normal]

    def jacobian(self, pose: np.ndarray) -> np.ndarray:
        """Derivatives for T0 translation, fixed-axis tilt and normal offset.

        Rotation about the print centre in radians gives delta n = omega x n.
        Translation and offset use metres. Yaw about n is unconstrained.
        """
        x: float
        y: float
        z: float
        x, y, z = pose[:3, 2]
        matrix: np.ndarray = np.zeros((4, 7))
        matrix[0, :3] = self.placement.matrix[:3, 2]
        matrix[0, 6] = -1
        matrix[1:, 3:6] = [[0, z, -y], [-z, 0, x], [y, -x, 0]]
        return matrix
