################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline, exposure-specific material coordinates on a moving railway.

No registration, qualification, adoption or extrapolation. The caller
supplies a validated calibrated track and original signed observations.
The persistent track is never mutated. Distances are material labels.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from dataclasses import dataclass
from math import isfinite

import numpy as np

from .archive import Record
from .archive import encode
from .archive import positive
from .archive import strings
from .factors import Estimate
from .factors import propagate
from .fusion import _point
from .rail import Track
from .rail import crossing
from .rail import difference
from .rail import speed
from .travel import Exposure
from .travel import Provenance


@dataclass(frozen=True)
class Binding:
    """Immutable dependency IDs within one independently confirmed epoch."""

    revision: str
    survey: str
    construction: str
    model: str
    envelope: str
    calibration: str
    registration: str
    association: str
    camera: str
    epoch: str

    def __post_init__(self) -> None:
        strings(*asdict(self).values())


def _plus(a: Estimate, b: Estimate) -> Estimate:
    if a.mean.shape != b.mean.shape or a.mean.ndim != 1:
        raise ValueError("Mismatched vectors")
    eye = np.eye(a.size)
    return propagate(a.mean + b.mean, (a, eye), (b, eye))


class _Span(Track):
    """Borrow survey columns. Only allocate changed knots and list spines."""

    def __init__(
        self, base: Track, interval: tuple[float, float], local: dict[int, Estimate]
    ) -> None:
        self.interval = interval
        self.distances = base.distances
        self.contacts = base.contacts.copy()
        self.slopes = base.slopes.copy()
        self.banks = base.banks.copy()
        for index, delta in local.items():
            if (
                type(index) is not int
                or not 0 <= index < len(self.contacts) - 1
                or delta.mean.shape != (6,)
            ):
                raise ValueError("Bad knot or deformation")
            for group, indices in (
                (self.contacts, [0, 1, 2]),
                (self.slopes, [3, 4]),
                (self.banks, [5]),
            ):
                group[index] = _plus(group[index], delta.select(indices))
                if not index:
                    group[-1] = group[0]

    def at(self, s: Estimate) -> tuple[Estimate, Estimate]:
        if (
            s.mean.shape != (1,)
            or not self.interval[0] <= s.mean[0] <= self.interval[1]
        ):
            raise ValueError("Outside contiguous rail support")
        return super().at(s)


@dataclass(frozen=True)
class Sample:
    """Post-validation inputs. All translations in m, rotations in rad.

    Rigid maps calibrated T0 geometry into instantaneous T0 geometry.
    Camera is T0_from_camera. Local deltas are dx,dy,dz, two plan slope
    changes and bank. An interval must cover both axles without a gap.
    Bounds are externally supported joint rear/front displacement limits
    in metres by physical cause. Absence has no numerical interpretation.
    """

    binding: Binding
    exposure: Exposure
    receipt_ns: int
    until_ns: int
    source_sha256: str
    support_id: str
    interval: tuple[float, float]
    rigid: Estimate
    camera: Estimate
    local: dict[int, Estimate]
    bounds_m: dict[str, tuple[float, float]]
    unresolved: frozenset[str]

    def check(self, expected: Binding, now: int) -> None:
        x = self.exposure
        positive(self.receipt_ns, self.until_ns, now)
        strings(self.support_id, *self.bounds_m, *self.unresolved)
        if (
            expected != self.binding
            or (expected.camera, expected.epoch) != (x.camera, x.epoch)
            or not x.stamp_ns <= self.receipt_ns <= now < self.until_ns
            or len(self.source_sha256) != 64
            or any(c not in "0123456789abcdef" for c in self.source_sha256)
        ):
            raise ValueError("Unmatched or expired railway support")
        lo, hi = self.interval
        if (
            not isfinite(lo)
            or not isfinite(hi)
            or lo >= hi
            or self.rigid.mean.shape != (4, 4)
            or self.camera.mean.shape != (4, 4)
            or any(
                len(v) != 2 or not all(isfinite(t) and t >= 0 for t in v)
                for v in self.bounds_m.values()
            )
        ):
            raise ValueError("Missing or invalid rail geometry")

    def provenance(self) -> Provenance:
        """Local immutable evidence for an original Reading. No wire schema."""
        return Provenance(
            encode(
                {
                    "schema": "oasis.world.rail-sample/1",
                    "binding": asdict(self.binding),
                    "endpoint": _point(self.exposure),
                    "received_ns": self.receipt_ns,
                    "until_ns": self.until_ns,
                    "source_sha256": self.source_sha256,
                    "support": self.support_id,
                    "interval_m": self.interval,
                    "T0_delta": self.rigid.record(),
                    "T0_from_camera": self.camera.record(),
                    "knots": {str(i): d.record() for i, d in self.local.items()},
                    "axle_bounds_m": self.bounds_m,
                    "unresolved": sorted(self.unresolved),
                }
            )
        )

    @classmethod
    def read(cls, proof: Provenance, exposure: Exposure) -> Sample:
        """Reconstruct historical inputs. This cannot confirm any binding."""
        v: Record = json.loads(proof.payload)
        if v["schema"] != "oasis.world.rail-sample/1" or encode(
            v["endpoint"]
        ) != encode(_point(exposure)):
            raise ValueError("Mismatched original exposure")
        result = cls(
            Binding(**v["binding"]),
            exposure,
            v["received_ns"],
            v["until_ns"],
            v["source_sha256"],
            v["support"],
            tuple(v["interval_m"]),
            Estimate.read(v["T0_delta"]),
            Estimate.read(v["T0_from_camera"]),
            {int(k): Estimate.read(d) for k, d in v["knots"].items()},
            {k: tuple(a) for k, a in v["axle_bounds_m"].items()},
            frozenset(v["unresolved"]),
        )
        if result.provenance() != proof:
            raise ValueError("Noncanonical or lossy rail evidence")
        return result

    def locate(
        self, base: Track, expected: Binding, now: int, s: Estimate, wheelbase: Estimate
    ) -> Location:
        """Use only at the exact supported exposure, never as a new reading."""
        self.check(expected, now)
        view = _Span(base, self.interval, self.local)
        local = view.body(s, wheelbase)
        local.unresolved |= self.unresolved
        if not self.bounds_m:
            local.unresolved |= {"joint axle limits unavailable"}
        pose = self.rigid.compose(local)
        camera_from_rail = self.camera.inverse().compose(self.rigid)
        return Location(
            self, s, pose, camera_from_rail, camera_from_rail.compose(local)
        )


@dataclass(frozen=True)
class Location:
    """Conditional pose and unwrapped material position at the original time."""

    sample: Sample
    s: Estimate
    t0_from_body: Estimate
    camera_from_rail: Estimate
    camera_from_body: Estimate

    def point(self, body_point: Estimate) -> Estimate:
        return self.t0_from_body.apply(body_point)

    def rear(self, body_point: Estimate, t0_from_axis: Estimate) -> Estimate:
        """Signed projection onto the original fixed physical reporting axis."""
        return t0_from_axis.inverse().apply(self.point(body_point)).select([0])


def _time(x: Exposure, origin_ns: int) -> Estimate:
    return Estimate(
        np.array([(x.stamp_ns - origin_ns) * 1e-9]),
        {k: np.asarray([v]) for k, v in x.clock.items()},
        x.timing_unresolved,
    )


@dataclass(frozen=True)
class Interval:
    """Two independently supported endpoints of an original continuous pair.

    Keeps all shared columns across both endpoints. Results are secants.
    Endpoint support does not certify motion or visibility in between.
    """

    a: Location
    b: Location
    used_ns: int

    def __post_init__(self) -> None:
        x, y = self.a.sample, self.b.sample
        x.check(x.binding, self.used_ns)
        y.check(x.binding, self.used_ns)
        u, v = x.exposure, y.exposure
        if (
            x.binding != y.binding
            or v.sequence != u.sequence + 1
            or v.uid == u.uid
            or v.pixels == u.pixels
            or v.stamp_ns <= u.stamp_ns
            or v.sensor_ns <= u.sensor_ns
            or y.receipt_ns >= x.until_ns
        ):
            raise ValueError("Discontinuous material pair")

    def elapsed(self) -> Estimate:
        u, v = self.a.sample.exposure, self.b.sample.exposure
        return difference(_time(v, u.stamp_ns), _time(u, u.stamp_ns))

    def relative_speed(self) -> Estimate:
        """Change of material label per second, not a T0 speed."""
        return speed(self.a.s, self.b.s, self.elapsed())

    def velocity(self, body_point: Estimate) -> Estimate:
        """XYZ secant velocity of the selected body point in T0, m/s."""
        return speed(self.a.point(body_point), self.b.point(body_point), self.elapsed())

    def carrier(self, base: Track) -> Estimate:
        """T0 displacement of the material point under the first contact."""

        def held(x: Sample) -> Estimate:
            p, _ = _Span(base, x.interval, x.local).at(self.a.s)
            p.unresolved |= x.unresolved
            return x.rigid.apply(p)

        return difference(held(self.b.sample), held(self.a.sample))

    def passage(
        self,
        body_point: Estimate,
        t0_from_axis: Estimate,
        plane: Estimate,
        *,
        direction: int,
        origin_ns: int,
    ) -> Estimate:
        """Strict signed T0 plane crossing in seconds from one integer epoch."""
        positive(origin_ns)
        x = self.a.rear(body_point, t0_from_axis)
        y = self.b.rear(body_point, t0_from_axis)
        if (
            plane.mean.shape != (1,)
            or direction not in (-1, 1)
            or not direction * (y.mean[0] - plane.mean[0]) > 0
            or (x.mean[0] - plane.mean[0]) * (y.mean[0] - plane.mean[0]) >= 0
        ):
            raise ValueError("No directional physical bracket")
        delay = crossing(x, y, self.elapsed(), plane)
        t = _plus(_time(self.a.sample.exposure, origin_ns), delay)
        t.unresolved |= {"within-bracket vehicle and rail motion"}
        return t


def planar_delta(pivot: Estimate, translation: Estimate, yaw: Estimate) -> Estimate:
    """Nominal T0 to instantaneous T0 about a specified pivot, yaw in rad.

    Translation describes the motion at the pivot. A positive yaw rotates
    +X toward +Y. Keep correlations from a common registration or camera.
    """
    if (
        pivot.mean.shape != (3,)
        or translation.mean.shape != (3,)
        or yaw.mean.shape != (1,)
    ):
        raise ValueError("Expected XYZ pivot and displacement and scalar yaw")
    c, s = np.cos(yaw.mean[0]), np.sin(yaw.mean[0])
    r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    m = np.eye(4)
    m[:3, :3] = r
    lever = r @ pivot.mean
    m[:3, 3] = pivot.mean + translation.mean - lever
    j = np.eye(6)[:, :3]
    rotation = np.array([lever[1], -lever[0], 0.0, 0.0, 0.0, 1.0])[:, None]
    return propagate(m, (pivot, j @ (np.eye(3) - r)), (translation, j), (yaw, rotation))


def cross_level(rise: Estimate, horizontal: Estimate) -> Estimate:
    """Bank in rad from +Y minus −Y rail head height and horizontal gap in m."""
    if (
        rise.mean.shape != (1,)
        or horizontal.mean.shape != (1,)
        or horizontal.mean[0] <= 0
    ):
        raise ValueError("Need a positive horizontal separation")
    z, y = rise.mean[0], horizontal.mean[0]
    scale = np.array([[1.0 / (z * z + y * y)]])
    return propagate(
        np.array([np.arctan2(z, y)]), (rise, y * scale), (horizontal, -z * scale)
    )
