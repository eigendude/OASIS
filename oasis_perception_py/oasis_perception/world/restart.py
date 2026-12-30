################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Session-local comparison of independently observed mounts with a prior."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

import numpy as np

from .archive import Record
from .archive import digest
from .archive import positive
from .archive import replay
from .archive import strings
from .archive import validate_mount
from .factors import Estimate


class Session:
    """One camera, boot, generation and source clock. No database writes.

    A mismatch quarantines the prior for the rest of the session. Distance,
    angle and freshness limits belong to the consumer. There is no cached
    current pose and no averaging across mount epochs.
    """

    def __init__(
        self,
        path: Path,
        revision: str,
        world_id: str,
        camera: str,
        identity: Record,
        stream: Record,
        start_ns: int,
    ) -> None:
        key, snapshot = replay(path)
        if revision != key or world_id != digest(snapshot["world"]):
            raise ValueError("Stale installation")
        self._world: Record = snapshot["world"]
        self._world_id: str = world_id
        self._saved: Record = snapshot["mounts"][camera]
        if self._saved["identity"] != identity:
            raise ValueError("Changed optics")
        strings(stream["boot"], stream["clock"], stream["generation"])
        positive(start_ns)
        self._path: Path = path
        self._revision: str = key
        self._camera: str = camera
        self._stream: Record = deepcopy(stream)
        self._last: int = start_ns
        if self._saved["stream"] == stream:
            self._last = max(start_ns, self._saved["exposure_ns"])
        self._quarantined: bool = False

    @property
    def prior(self) -> Estimate | None:
        """Historical search seed only, even after a successful comparison."""
        return (
            None
            if self._quarantined
            else Estimate.read(
                self._saved["posterior"]
                if "posterior" in self._saved
                else self._saved["pose"]
            )
        )

    def observe(
        self,
        observation: Record,
        *,
        now_ns: int,
        max_age_ns: int,
        translation_m: float,
        angle_rad: float,
    ) -> Estimate | None:
        """Return only the independent current fit, at its own exposure."""
        prior: Estimate | None = self.prior
        positive(now_ns, max_age_ns)
        if (
            not np.isfinite([translation_m, angle_rad]).all()
            or min(translation_m, angle_rad) < 0
        ):
            raise ValueError("Invalid compatibility bounds")
        if prior is None:
            return None
        if (
            observation["stream"] != self._stream
            or observation["identity"] != self._saved["identity"]
            or observation["world"] != self._world_id
            or observation["epoch"] != self._saved["epoch"]
            or observation["parent"] != self._saved["parent"]
            or observation["state"] == "moving"
            or replay(self._path)[0] != self._revision
        ):
            self._quarantined = True
            return None
        stamp: int = observation["exposure_ns"]
        positive(stamp)
        if stamp <= self._last or stamp > now_ns:
            return None
        self._last = stamp
        if observation["state"] == "settling":
            self._quarantined = True
            return None
        if (
            now_ns - stamp > max_age_ns
            or (
                observation["receipt_clock"] == self._stream["clock"]
                and observation["receipt_ns"] > now_ns
            )
            or now_ns > observation["until_ns"]
            or observation["kind"] != "independent-full"
            or observation["state"] != "validated"
        ):
            return None
        validate_mount(self._world, self._camera, observation)
        fresh: Estimate = Estimate.read(observation["pose"])
        d: np.ndarray = prior.mean[:3, 3] - fresh.mean[:3, 3]
        r: np.ndarray = fresh.mean[:3, :3] @ prior.mean[:3, :3].T
        if (
            np.linalg.norm(d) > translation_m
            or np.arctan2(
                np.linalg.norm((r - r.T)[[2, 0, 1], [1, 2, 0]]), np.trace(r) - 1
            )
            > angle_rad
        ):
            self._quarantined = True
            return None
        return fresh
