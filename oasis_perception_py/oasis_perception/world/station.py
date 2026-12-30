################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read-only diagnostics for the Station v1 pose and mount evidence pair."""

from __future__ import annotations

import numpy as np

from .archive import Record
from .archive import positive
from .evidence import Evidence
from .evidence import report
from .evidence import transform
from .factors import Estimate
from .factors import root


class Station:
    """Exact exposure join for display. No permanent or current pose authority.

    v1 has no hardware boot, serial or lens revision on the pose topic.
    The matched registration hypothesis below must never enter confirm().
    """

    def __init__(self, runtime: Evidence) -> None:
        self.runtime: Evidence = runtime
        self.source: Record | None = None
        self.last: int = runtime.start
        self.pending: dict[int, Record] = {}

    def bind(self, row: Record) -> None:
        self.pending.clear()
        self.source = None
        if (
            row["schema"] != "oasis.map-source/1"
            or row["installation"] != self.runtime.owner.installation
            or row["survey_matches"] is not True
        ):
            raise ValueError("Mismatched active map")
        positive(row["map_ns"], row["survey_ns"])
        self.source = row

    def push(self, key: str, stamp: int, value: Record, now_ns: int) -> Record | None:
        if not self.last < stamp <= now_ns or not self.runtime.owner.attached:
            return None
        item: Record = self.pending.setdefault(stamp, {})
        if key in item:
            item["conflict"] = True
        item[key] = value
        # Same depth as the WorldCamera pose and evidence publishers
        while len(self.pending) > 5:
            del self.pending[min(self.pending)]
        if not ("pose" in item and "support" in item) or "conflict" in item:
            return None
        self.last = stamp
        self.pending = {t: v for t, v in self.pending.items() if t > stamp}
        fields: list[str] = item["support"]["wire"].split()
        owner = self.runtime.owner
        if (
            len(fields) not in (34, 35)
            or fields[0] != "v1"
            or fields[12] != owner.survey
        ):
            raise ValueError("Unknown Station evidence")
        exposure, entry, done, generation, revision, epoch = map(int, fields[1:7])
        positive(exposure, entry, done, generation, revision)
        if (
            self.source is None
            or self.source["map_ns"] != revision
            or not generation <= exposure == stamp <= entry <= done <= now_ns
            or epoch < 0
            or fields[7:9] != ["0", "full"]
            or int(fields[10]) != stamp
            or fields[13:15] != ["640", "480"]
        ):
            return None
        legacy: Record = owner.world["legacy"]
        expected: np.ndarray = np.r_[
            np.ravel(legacy["station_k"]), np.ravel(legacy["station_d"])
        ]
        if not np.array_equal(np.asarray(fields[15:29], float), expected):
            raise ValueError("Different Station intrinsics")
        pose: np.ndarray = transform(item["pose"]["xyz_xyzw"])
        c: np.ndarray = np.asarray(item["pose"]["covariance"], float).reshape(6, 6)
        root(c)
        anchor: Estimate = self.runtime.route.contacts[1]
        # WorldCamera::Registered already includes Alignment. Extract only
        # the common J1 translation. Leave angular floors in the remainder.
        shared: Estimate = Estimate(
            pose,
            {k: np.vstack((v, np.zeros_like(v))) for k, v in anchor.factors.items()},
        )
        remaining: np.ndarray = c - shared.cross(shared)
        remainder: np.ndarray = root(remaining)
        curve: Estimate = self.runtime.route.body(
            Estimate(self.runtime.route.distances[1:2]),
            Estimate(np.array([0.160]), unresolved=frozenset(["axle spacing"])),
        )
        relative: Estimate = shared.inverse().compose(curve)
        optical: Estimate = (
            Estimate(pose, {"remainder": remainder})
            .inverse()
            .compose(Estimate(curve.mean))
        )
        relative.unresolved |= {"Station v1 optical remainder and joint registration"}
        return {
            "schema": "oasis.station-relative/1",
            "revision": owner.revision,
            "exposure_ns": stamp,
            "receipt_ns": now_ns,
            "input": item,
            "map": self.source,
            "current": False,
            "absolute_covariance": None,
            "hypothesis": "same installed survey and WorldCamera alignment",
            "optical_from_body_at_J1": report(relative),
            "camera_body_cross": shared.cross(curve).tolist(),
            "camera_remainder": remaining.tolist(),
            "relative_remainder": optical.cross(optical).tolist(),
        }
