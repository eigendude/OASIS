################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Versioned evidence consumers for the installed railway and optical sensors."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from oasis_perception.spatial import skew

from . import plane
from .archive import Record
from .archive import digest
from .archive import positive
from .archive import strings
from .archive import validate_estimate
from .archive import validate_sources
from .factors import Estimate
from .factors import root
from .factors import stack
from .fusion import Fusion
from .rail import Track
from .rail import crossing
from .rail import difference
from .rail import speed
from .runtime import World
from .survey import track
from .travel import Policy


def transform(xyz_xyzw: list[float]) -> np.ndarray:
    """Recover a rigid pose from the ROS position and XYZW quaternion."""
    data: np.ndarray = np.asarray(xyz_xyzw, float)
    if (
        data.shape != (7,)
        or not np.isfinite(data).all()
        or abs(np.linalg.norm(data[3:]) - 1) > 1e-8
    ):
        raise ValueError("Invalid quaternion or position")
    a: np.ndarray = skew(data[3:6])
    pose: np.ndarray = np.eye(4)
    pose[:3, :3] += 2 * (a @ a + data[6] * a)
    pose[:3, 3] = data[:3]
    return pose


def report(value: Estimate) -> Record:
    """Preserve signed components, including when no total is justified."""
    absolute: np.ndarray | None = value.covariance if value.factors else None
    return value.record() | {
        "linearization_order": 1,
        "conditional_covariance": (
            value.cross(value).tolist() if value.factors else None
        ),
        "absolute_covariance": None if absolute is None else absolute.tolist(),
    }


@dataclass
class Sample:
    stamp: int  # Source clock ns, increasing within a camera epoch
    position: Estimate  # Unwrapped longitudinal position, m
    clock: Estimate  # Time correction in seconds with shared clock terms
    support: str  # Original evidence locator
    calibration: str  # Common vehicle, target and calibration fingerprint
    definitions: Record  # Ordered factor definitions for the bracket
    bounds: Record | None  # Source bounds, never interpreted as variances


class Evidence:
    """One installed world revision. Reset all time joins on revision change."""

    def __init__(self, owner: World, start_ns: int) -> None:
        self.owner: World = owner
        self.revision: str = owner.revision
        self.start: int = start_ns
        self.last_query: int = start_ns
        self.route: Track = track(owner.world)
        self.previous: dict[str, Sample] = {}
        self.planes: dict[str, int] = {}

    def fusion(self, policy: Policy, association: str, wheelbase: Estimate) -> Fusion:
        """Open one observational timeline for the validated measurement owner."""
        return Fusion(self, policy, association, wheelbase)

    def consume(self, row: Record, now_ns: int) -> Record:
        """Never infer a visual observation from a prediction or a replay."""
        if self.revision != self.owner.revision or not self.owner.attached:
            raise ValueError("Inactive world")
        positive(now_ns)
        schema: str = row["schema"]
        if schema == "oasis.boxcar/1":
            return self.boxcar(row, now_ns)
        if schema not in ("oasis.visual/1", "oasis.feature/1", "oasis.wall/1"):
            raise ValueError("Unsupported observation")
        m: Record = row["mount"]
        camera: Estimate = self.owner.confirm(row, self.start, now_ns)
        result: Record = {
            "schema": "oasis.observation/1",
            "revision": self.revision,
            "input": row,
            "T0_from_optical": report(camera),
            "receipt_ns": now_ns,
            "exposure_ns": m["exposure_ns"],
            "until_ns": self.owner.deadline(m),
            "bounds": row.get("bounds"),
        }
        if schema == "oasis.wall/1":
            result.update(self.wall(row, camera))
        if schema == "oasis.feature/1":
            result.update(self.feature(row, camera))
        return result

    def boxcar(self, row: Record, now_ns: int) -> Record:
        """Separate conditional state and survey terms when their link is absent."""
        query: int = row["query_ns"]
        positive(query, row["observed_ns"])
        if (
            row["installation"] != self.owner.installation
            or row["clock"] != "ROS"
            or row["frame"] != "T0"
            or not self.last_query < query <= now_ns
            or row["observed_ns"] > query
        ):
            raise ValueError("Foreign, stale or reordered posterior")
        state: np.ndarray = np.array(row["state"], float)
        c: np.ndarray = np.array(row["covariance"], float).reshape(2, 2)
        root(c)
        if state.shape != (2,) or not np.isfinite(state).all():
            raise ValueError("Invalid track state")
        extension: Record = {}
        if "fusion" in row:
            full: Record = row["fusion"]
            s_v = Estimate.read(full["state"])
            span_fused = Estimate.read(full["wheelbase"])
            from .accelerated import body as axle_pose

            total = axle_pose(self.route, s_v, span_fused)
            total.unresolved |= {"higher order rotation coupling on weak axes"}
            if (
                row["revision"] != self.revision
                or not self.start < row["anchor_ns"] <= row["observed_ns"]
                or row["prediction"] != (query > row["observed_ns"])
                or row["current_observation"] is not False
                or not np.array_equal(s_v.mean, state)
                or not np.allclose(c, s_v.cross(s_v), atol=1e-14, rtol=1e-10)
                or not np.allclose(
                    total.cross(total).ravel(),
                    row["legacy_covariance"],
                    atol=1e-14,
                    rtol=1e-10,
                )
                or not np.allclose(
                    s_v.cross(total), full["state_pose_cross"], atol=1e-14, rtol=1e-10
                )
            ):
                raise ValueError("Inconsistent world posterior")
            extension = {
                "body": report(total),
                "state": report(s_v),
                "state_pose_cross": s_v.cross(total).tolist(),
            }
        # Unit sensitivity is a derivative only, never a stochastic source
        s: Estimate = Estimate(state[:1], {"ds": np.ones((1, 1))})
        span: Estimate = Estimate(
            np.array([0.160]), unresolved=frozenset(["wheelbase"])
        )
        if extension:
            span = span_fused
        body: Estimate = self.route.body(s, span)
        body.unresolved |= {"higher order rotation coupling on weak axes"}
        j: np.ndarray = body.factors.pop("ds")
        if not np.allclose(transform(row["xyz_xyzw"]), body.mean, atol=1e-8, rtol=0):
            raise ValueError("Inconsistent axle pose")
        self.last_query = query
        return {
            "schema": "oasis.vehicle/1",
            "revision": self.revision,
            "input": row,
            "receipt_ns": now_ns,
            "current_observation": False,
            **extension,
            "body_at_fixed_s": report(body),
            "dpose_ds": j.ravel().tolist(),
            "pose_state_term": (j @ j.T * c[0, 0]).tolist(),
            "pose_state_cross_term": (j @ c[:1]).tolist(),
            "absolute_covariance": None,
            "unresolved": row["unresolved"],
        }

    def wall(self, row: Record, camera: Estimate) -> Record:
        """Join the IR fit to its exact visual and calibrated optical transform."""
        m: Record = row["mount"]
        obs: Record = row["plane"]
        measured: Estimate = plane.observation(obs)
        depth: Record = m["identity"]["depth"]
        extrinsic: Estimate = validate_estimate(
            depth["rgb_from_ir"], 6, self.owner.world["sources"] | m["sources"]
        )
        camera_id: str = row["camera"]
        stamps: list[int] = obs["support"]["exposures_ns"]
        if (
            obs["sensor"] != camera_id
            or any(obs[k] != depth[k] for k in ("calibration", "frame"))
            or any(
                obs[k] != m["stream"]["depth"][k]
                for k in ("clock", "boot", "generation")
            )
            or not obs["boot"]
            or row["same_ros_clock"] is not True
            or obs["exposure_ns"] != m["exposure_ns"]
            or min(stamps) <= max(self.start, self.planes.get(camera_id, 0))
            or obs["exposure_ns"] - min(stamps) > m["limits"]["max_age_ns"]
            or obs["evidence"] == m["support"]
            or not row["disjoint_support"] is True
        ):
            raise ValueError("Unmatched calibration or reused W0 support")
        rgb: Estimate = plane.transfer(extrinsic, measured)
        residual: Estimate = plane.innovation(camera, rgb)
        self.planes[camera_id] = max(stamps)
        return {"plane_rgb": report(rgb), "innovation": report(residual)}

    def feature(self, row: Record, camera: Estimate) -> Record:
        """Linearize one unique branch at a matched pixel, in SI and px."""
        m: Record = row["mount"]
        key: str = row["camera"]
        stamp: int = m["exposure_ns"]
        prior: Sample | None = self.previous.get(key)
        sources: Record = self.owner.world["sources"] | m["sources"]
        validate_sources(row["sources"])
        for name, definition in row["sources"].items():
            if sources.setdefault(name, definition) != definition:
                raise ValueError("Factor identity collision")
        if prior and any(prior.definitions.get(k, v) != v for k, v in sources.items()):
            raise ValueError("Changed factor definition")
        strings(row["vehicle"], row["branch"])
        if row["unique"] is not True:
            raise ValueError("Ambiguous feature")
        pixel, feature, span, clock, target = [
            validate_estimate(row[k], size, sources)
            for k, size in (
                ("pixel", 2),
                ("feature", 3),
                ("wheelbase", 1),
                ("time_error_s", 1),
                ("target", 1),
            )
        ]
        if not (
            0 <= pixel.mean[0] < m["identity"]["width"]
            and 0 <= pixel.mean[1] < m["identity"]["height"]
        ):
            raise ValueError("Pixel outside calibration grid")
        lens: Estimate = Estimate.read(m["identity"]["intrinsics"])
        s: Estimate = self.route.constrain(
            row["s_m"], span, feature, camera, lens, pixel
        )
        body: Estimate = self.route.body(s, span)
        body.unresolved |= {"higher order rotation coupling on weak axes"}
        local: Estimate = camera.inverse().compose(body)
        identity: str = digest(
            {k: row[k] for k in ("vehicle", "branch", "target", "wheelbase", "feature")}
        )
        current: Sample = Sample(
            stamp, s, clock, m["support"], identity, sources, row.get("bounds")
        )
        out: Record = {
            "chainage": report(s),
            "body": report(body),
            "optical_from_body": report(local),
            "camera_body_cross": camera.cross(body).tolist(),
        }
        if (
            prior
            and identity == prior.calibration
            and stamp - prior.stamp <= m["limits"]["max_age_ns"]
        ):
            dt: Estimate = difference(clock, prior.clock)
            dt.mean += (stamp - prior.stamp) * 1e-9
            velocity: Estimate = speed(prior.position, s, dt)
            velocity.unresolved |= {"within-bracket dynamics"}
            out.update(
                first_ns=prior.stamp,
                first_support=prior.support,
                first_bounds=prior.bounds,
                state=report(stack(s, velocity)),
                dt=report(dt),
                first_position=report(prior.position),
                lag_covariance=prior.position.cross(s).tolist(),
            )
            if (prior.position.mean[0] - target.mean[0]) * (
                s.mean[0] - target.mean[0]
            ) <= 0 and velocity.mean[0]:
                event: Estimate = crossing(prior.position, s, dt, target)
                event.unresolved |= {"within-bracket dynamics"}
                out["crossing_after_first_s"] = report(event)
        self.previous[key] = current
        return out
