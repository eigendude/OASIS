################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Observational MegaPegasus track, created afresh for each world revision."""

from __future__ import annotations

from typing import TYPE_CHECKING

import cv2 as cv
import numpy as np

from .archive import Record
from .factors import Estimate
from .smoothing import Trajectory
from .travel import Exposure
from .travel import Policy
from .travel import Reading
from .travel import Window


def _xyz_xyzw(matrix: np.ndarray) -> list[float]:
    # Fixed T0 pose, XYZW quaternion as in StateEvidence
    vector: np.ndarray = cv.Rodrigues(matrix[:3, :3])[0].ravel()
    angle: float = float(np.linalg.norm(vector))
    return np.r_[
        matrix[:3, 3], vector * 0.5 * np.sinc(angle / (2 * np.pi)), np.cos(0.5 * angle)
    ].tolist()


def _point(r: Exposure) -> Record:
    return {
        "camera": r.camera,
        "epoch": r.epoch,
        "uid": r.uid,
        "stamp_ns": r.stamp_ns,
        "sensor_ns": r.sensor_ns,
        "header_ns": r.header_ns,
        "timing_unresolved": sorted(r.timing_unresolved),
        "sequence": r.sequence,
        "exposure_ns": r.exposure_ns,
        "clock": dict(r.clock),
        "pixels": r.pixels,
    }


if TYPE_CHECKING:
    from .evidence import Evidence


class Fusion:
    """One validated, unwrapped association, never a controller input.

    New route hypothesis, vehicle or survey requires a fresh instance.
    The upstream owner validates exact optical identities and permissions.
    No recovered camera, provisional registration or previous state is
    promoted to a measurement by this layer.
    """

    def __init__(
        self, runtime: Evidence, policy: Policy, association: str, wheelbase: Estimate
    ) -> None:
        if not association or wheelbase.mean.shape != (1,) or wheelbase.mean[0] <= 0:
            raise ValueError("Invalid vehicle or route")
        self.runtime: Evidence = runtime
        self.association: str = association
        self.wheelbase: Estimate = Estimate.read(wheelbase.record())
        self.window: Window = Window(policy, runtime.start, runtime.revision)
        self.active: dict[str, tuple[int, int, int]] = {}

    def _guard(self, now: int) -> None:
        self.window.advance(now)
        owner = self.runtime.owner
        if not owner.attached or owner.revision != self.window.revision:
            raise ValueError("Obsolete world")
        for camera, (_, until, _) in list(self.active.items()):
            if now >= until or camera in owner.quarantined:
                self.cut(camera)

    def bind(
        self,
        camera: str,
        epoch: str,
        *,
        survey: str,
        confirmed_ns: int,
        until_ns: int,
        now: int,
        view: int = 0,
    ) -> None:
        """Bind only an exact post-start confirmation after validated intake.

        confirmed_ns is the earliest confirmed exposure, not delivery time.
        View is the existing source mask bit or zero for a new source.
        """
        self._guard(now)
        if (
            camera in self.runtime.owner.quarantined
            or survey != self.runtime.owner.survey
            or not self.window.start < confirmed_ns <= now < until_ns
            or view not in (0, 1, 2, 4, 8, 16)
        ):
            raise ValueError("Inactive registration")
        if self.window.epochs.get(camera) == epoch:
            first, _, old_view = self.active[camera]
            if view != old_view:
                raise ValueError("Changed camera source")
            confirmed_ns = min(first, confirmed_ns)
        self.window.bind(camera, epoch)
        self.active[camera] = (confirmed_ns, until_ns, view)

    def cut(self, camera: str) -> None:
        """Hard cut after withdrawal of a mount, placement or optical track."""
        self.active.pop(camera, None)
        self.window.cut(camera)

    def insert(self, row: Reading, now: int) -> bool:
        self._guard(now)
        if (
            row.end.camera not in self.active
            or row.endpoints[0].stamp_ns < self.active[row.end.camera][0]
        ):
            raise ValueError("No current confirmation")
        return self.window.insert(row, now)

    def retract(self, endpoint: Exposure, now: int) -> None:
        self._guard(now)
        self.window.retract(endpoint, now)

    def solve(self, now: int) -> Trajectory | None:
        """Guard queries for direct trajectory and passage consumers too."""
        self._guard(now)
        return self.window.solve(now)

    def query(self, now: int) -> Record | None:
        """Return the conditional state and compatible T0 pose at ROS time."""
        from .evidence import report

        solution: Trajectory | None = self.solve(now)
        if solution is None or solution.joint.size < 2:
            return None
        observed: int = solution.observed_ns
        if self.window.optimized:
            from .accelerated import body
            from .accelerated import terminal

            state, weights = terminal(solution, now)
            pose = body(self.runtime.route, state, self.wheelbase)
            knots = solution.times + ((now,) if now > observed else ())
        else:
            if now > observed:
                solution = solution.predict(now)
            state = solution.state(now)
            weights = solution.weights[-2:]
            pose = self.runtime.route.body(state.select([0]), self.wheelbase)
            knots = solution.times
        pose.unresolved |= {"higher order rotation coupling on weak axes"}
        views: int = 0
        history: list[Record] = []
        sources: dict[str, str] = {}
        # Preserve each deterministic input magnitude and its signed gain.
        # Absolute errors and approximation residuals remain unresolved.
        for r, weight in zip(solution.rows, weights.T, strict=True):
            if r.end.stamp_ns == observed:
                views |= self.active[r.end.camera][2]
            history.append(
                {
                    "endpoints": [_point(t) for t in r.endpoints],
                    "m": r.metres,
                    "input_bounds_m": dict(r.bounds),
                    "signed_state_gain": weight.tolist(),
                    "factors_m": dict(r.factors),
                    "unresolved": sorted(r.unresolved),
                }
            )
            if r.provenance is not None:
                key = r.provenance.digest
                history[-1]["source_sha256"] = key
                if key not in sources:
                    sources[key] = r.provenance.payload.decode("utf-8")
        cov: np.ndarray = pose.cross(pose)
        return {
            "schema": "oasis.boxcar/1",
            "frame": "T0",
            "clock": "ROS",
            "installation": self.runtime.owner.installation,
            "revision": self.window.revision,
            "association": self.association,
            "views": views,
            "query_ns": now,
            "observed_ns": observed,
            "anchor_ns": solution.anchor_ns,
            "current_observation": False,
            "prediction": now > observed,
            "state": state.mean.tolist(),
            "covariance": state.cross(state).ravel().tolist(),
            "xyz_xyzw": _xyz_xyzw(pose.mean),
            "legacy_covariance": cov.ravel().tolist(),
            "absolute_covariance": None,
            "bounds": None,
            "unresolved": sorted(pose.unresolved),
            "fusion": {
                "state": report(state),
                "wheelbase": self.wheelbase.record(),
                "body": report(pose),
                "state_pose_cross": state.cross(pose).tolist(),
                "observations": history,
                "source_evidence_utf8": sources,
                "residual_chi2": solution.nis,
                "residual_rank": solution.rank,
                "density_m2_s3": solution.policy.density,
                "knot_ns": list(knots),
            },
        }
