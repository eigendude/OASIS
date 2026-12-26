################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Named rigid objects, mounting planes and independent pose evidence in SI."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any

import cv2 as cv
import numpy as np


Spec = dict[str, Any]


def vector(value: Any, size: int = 3) -> np.ndarray:
    result: np.ndarray = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError("Expected finite coordinates")
    return result


def transform(xyz: Any, rotation: Any) -> np.ndarray:
    """Parent from child, metres and Rodrigues radians."""
    result: np.ndarray = np.eye(4)
    result[:3, 3] = vector(xyz)
    result[:3, :3] = cv.Rodrigues(vector(rotation))[0]
    return result


def skew(v: np.ndarray) -> np.ndarray:
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


@dataclass
class Placement:
    """Source factors preserve cross terms when two landmarks share a mount."""

    matrix: np.ndarray
    stamp_ns: int = 0
    sources: dict[str, np.ndarray] = field(default_factory=dict)
    reference: bool = True

    def __post_init__(self) -> None:
        """Reject reflections, non-rigid frames and malformed uncertainty."""
        if any(
            v.ndim != 2 or v.shape[0] != 6 or not np.isfinite(v).all()
            for v in self.sources.values()
        ):
            raise ValueError("Invalid uncertainty factor")
        m: np.ndarray = self.matrix
        if (
            m.shape != (4, 4)
            or self.stamp_ns < 0
            or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-9, rtol=0)
            or np.linalg.det(m[:3, :3]) < 0
        ):
            raise ValueError("Invalid rigid placement")

    def compose(self, local: Placement) -> Placement:
        if self.stamp_ns and local.stamp_ns and self.stamp_ns != local.stamp_ns:
            raise ValueError("Different pose epochs")
        r: np.ndarray = self.matrix[:3, :3]
        lever: np.ndarray = np.eye(6)
        lever[:3, 3:] = -skew(r @ local.matrix[:3, 3])
        axes: np.ndarray = np.kron(np.eye(2), r)
        sources: dict[str, np.ndarray] = {k: lever @ v for k, v in self.sources.items()}
        for k, v in local.sources.items():
            sources[k] = sources.get(k, 0) + axes @ v
        return Placement(
            self.matrix @ local.matrix,
            self.stamp_ns or local.stamp_ns,
            sources,
            self.reference and local.reference,
        )

    def inverse(self) -> Placement:
        axes: np.ndarray = np.kron(np.eye(2), self.matrix[:3, :3].T)
        shift: np.ndarray = np.eye(6)
        shift[:3, 3:] = skew(self.matrix[:3, 3])
        return Placement(
            np.linalg.inv(self.matrix),
            self.stamp_ns,
            {k: -axes @ shift @ v for k, v in self.sources.items()},
            self.reference,
        )

    def cross(self, other: Placement) -> np.ndarray:
        result: np.ndarray = np.zeros((6, 6))
        for key in self.sources.keys() & other.sources.keys():
            result += self.sources[key] @ other.sources[key].T
        return result

    @property
    def covariance(self) -> np.ndarray:
        return self.cross(self)


def measured(matrix: np.ndarray, name: str, spec: Spec) -> Placement:
    sigma: np.ndarray = vector(spec.get("sigma", [0.0] * 6), 6)
    if np.any(sigma < 0):
        raise ValueError("Negative placement uncertainty")
    return Placement(matrix, int(spec.get("stamp_ns", 0)), {name: np.diag(sigma)})


def hinge(spec: Spec, angle: float, source: str) -> Placement:
    """Rotation about a line in the parent's coordinate system."""
    axis: np.ndarray = vector(spec["axis"]).copy()
    if not np.isfinite(angle) or float(spec.get("sigma_rad", 0)) < 0:
        raise ValueError("Invalid hinge angle or uncertainty")
    if not np.linalg.norm(axis) > 0:
        raise ValueError("Zero hinge axis")
    axis /= np.linalg.norm(axis)
    pivot: np.ndarray = vector(spec.get("pivot_m", [0, 0, 0]))
    pose: np.ndarray = transform([0, 0, 0], axis * angle)
    pose[:3, 3] = pivot - pose[:3, :3] @ pivot
    jac: np.ndarray = np.r_[np.cross(axis, pose[:3, 3] - pivot), axis][:, None]
    return Placement(
        pose, sources={source: jac * float(spec.get("sigma_rad", 0))}, reference=False
    )


def observed_object(
    camera: Placement,
    optical_from_print: Placement,
    object_from_print: Placement,
    used: set[str],
    object_name: str,
) -> Placement:
    """Locate a moving body from an independently registered optical frame."""
    if (
        object_name in used
        or not camera.reference
        or not camera.stamp_ns
        or camera.stamp_ns != optical_from_print.stamp_ns
    ):
        raise ValueError("Need independent camera support at the exposure")
    result: Placement = camera.compose(optical_from_print).compose(
        object_from_print.inverse()
    )
    result.reference = False
    return result


class Room:
    """Resolve a hierarchy in T0. Missing dynamic observations stay unknown."""

    def __init__(self, config: Spec) -> None:
        if config.get("frame") != "T0":
            raise ValueError("Expected T0 room")
        self.objects: dict[str, Spec] = config.get("objects", {})
        self.surfaces: dict[str, Spec] = config.get("surfaces", {})
        if self.objects.keys() & self.surfaces.keys() or {"T0", "W0"} & (
            self.objects.keys() | self.surfaces.keys()
        ):
            raise ValueError("Duplicate or reserved frame name")
        self.parents: dict[str, Spec] = self.objects | self.surfaces
        for name, node in self.parents.items():
            if node.get("category", "fixed") not in (
                "fixed",
                "repositionable",
                "movable",
            ):
                raise ValueError("Unknown placement category")
            visited: set[str] = set()
            current: str = name
            while current not in ("T0", "W0"):
                if current not in self.parents or current in visited:
                    raise ValueError(f"Missing or cyclic parent {current}")
                visited.add(current)
                current = self.parents[current].get("parent", "T0")

    def frame(
        self, name: str, states: dict[str, Placement] | None = None
    ) -> Placement | None:
        if name == "T0":
            return Placement(np.eye(4))
        if name == "W0":
            # Facing the paper, right is -X. This makes right x up = +Y.
            return Placement(
                np.array([[-1.0, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
            )
        if name not in self.parents:
            raise ValueError(f"Unknown frame {name}")
        spec: Spec = self.parents[name]
        parent: Placement | None = self.frame(spec.get("parent", "T0"), states)
        if parent is None:
            return None
        moving: bool = spec.get("category") == "movable" or "hinge" in spec
        if states and name in states:
            local: Placement = states[name]
            if moving and not local.stamp_ns:
                raise ValueError("A moving object requires an observation epoch")
        else:
            if (
                spec.get("unknown")
                or (moving and not spec.get("stamp_ns"))
                or (spec.get("category") == "repositionable" and "xyz_m" not in spec)
            ):
                return None
            local = measured(
                transform(spec.get("xyz_m", [0] * 3), spec.get("rvec_rad", [0] * 3)),
                name,
                spec,
            )
            if "hinge" in spec:
                joint: Spec = spec["hinge"]
                if "angle_rad" not in joint:
                    return None
                local = hinge(
                    joint, float(joint["angle_rad"]), name + "/hinge"
                ).compose(local)
        result: Placement = parent.compose(local)
        result.reference &= not moving
        return result

    def place(
        self, spec: Spec, name: str, states: dict[str, Placement] | None = None
    ) -> Placement | None:
        if "surface" in spec:
            surface: str = spec["surface"]
            if surface != "W0" and surface not in self.surfaces:
                raise ValueError(f"Unknown surface {surface}")
            if any(k in spec for k in ("xyz_m", "rvec_rad", "parent")):
                raise ValueError("Conflicting free and surface placement")
            parent: Placement | None = self.frame(surface, states)
            pose: np.ndarray = transform(
                [spec["u_m"], spec["v_m"], spec.get("standoff_m", 0)],
                [0, 0, np.deg2rad(float(spec.get("rotation_deg", 0)))],
            )
        else:
            if any(k in spec for k in ("u_m", "v_m", "rotation_deg", "standoff_m")):
                raise ValueError("Missing mounting surface")
            parent = self.frame(spec.get("parent", "T0"), states)
            pose = transform(spec["xyz_m"], spec["rvec_rad"])
        return parent.compose(measured(pose, "mount/" + name, spec)) if parent else None

    def candidates(
        self, observed: Placement, distance_m: float, normal_rad: float
    ) -> list[str]:
        """Suggest possible mounts without promoting a geometric coincidence."""
        result: list[str] = []
        for name in ["W0", *self.surfaces]:
            surface: Placement | None = self.frame(name)
            if surface:
                local: np.ndarray = np.linalg.inv(surface.matrix) @ observed.matrix
                if abs(local[2, 3]) <= distance_m and local[2, 2] >= np.cos(normal_rad):
                    result.append(name)
        return result


def refine_object(observations: list[Placement]) -> tuple[Placement, np.ndarray]:
    """Combine nearby body estimates at one epoch with common source errors.

    Each input is an observed_object result from a different print or
    independent view. Return the fitted pose and each original residual
    in world XYZ and rotation-vector coordinates. This local linear fit
    does not establish an absolute reference for the observing cameras.
    """
    if (
        not observations
        or not observations[0].stamp_ns
        or any(p.stamp_ns != observations[0].stamp_ns for p in observations)
    ):
        raise ValueError("Expected object observations at a common epoch")
    n: int = len(observations)
    cov: np.ndarray = np.block(
        [[a.cross(b) for b in observations] for a in observations]
    )
    design: np.ndarray = np.tile(np.eye(6), (n, 1))
    if np.linalg.matrix_rank(cov) != 6 * n:
        raise ValueError("Need independent measurement noise for every pose")
    precision: np.ndarray = np.linalg.solve(cov, design)
    gain: np.ndarray = np.linalg.solve(design.T @ precision, precision.T)
    estimate: np.ndarray = observations[0].matrix.copy()

    def residuals() -> np.ndarray:
        return np.stack(
            [
                np.r_[
                    p.matrix[:3, 3] - estimate[:3, 3],
                    cv.Rodrigues(p.matrix[:3, :3] @ estimate[:3, :3].T)[0].ravel(),
                ]
                for p in observations
            ]
        )

    for _ in range(8):
        error: np.ndarray = residuals()
        if np.max(np.linalg.norm(error[:, 3:], axis=1)) > 0.25:
            raise ValueError("Inconsistent mounting orientations")
        step: np.ndarray = gain @ error.ravel()
        if np.linalg.norm(step) < 1e-9:
            break
        estimate[:3, 3] += step[:3]
        estimate[:3, :3] = cv.Rodrigues(step[3:])[0] @ estimate[:3, :3]
    else:
        raise ValueError("Object fit did not converge")
    sources: dict[str, np.ndarray] = {}
    for i, pose in enumerate(observations):
        for name, factor in pose.sources.items():
            sources[name] = sources.get(name, 0) + gain[:, 6 * i : 6 * i + 6] @ factor
    return Placement(estimate, observations[0].stamp_ns, sources, False), error
