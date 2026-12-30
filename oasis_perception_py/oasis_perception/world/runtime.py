################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Single-writer accepted revisions, independent exposure confirmations."""

from __future__ import annotations

import json
from collections.abc import Iterator
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path

import numpy as np

from .archive import FORMAT
from .archive import Record
from .archive import append_revision
from .archive import digest
from .archive import positive
from .archive import recover
from .archive import replay
from .archive import resolve
from .archive import strings
from .archive import validate_mount
from .archive import writer
from .factors import Estimate
from .update import condition
from .update import residual


def compatible(old: Record, new: Record, limits: Record) -> bool:
    """Consumer-defined stationarity envelope. Never pool across a step."""
    a, b = (np.asarray(x["pose"]["mean"], float) for x in (old, new))
    r: np.ndarray = b[:3, :3] @ a[:3, :3].T
    angle: float = float(
        np.arctan2(np.linalg.norm((r - r.T)[[2, 0, 1], [1, 2, 0]]), np.trace(r) - 1)
    )
    translation: float = limits["translation_m"]
    rotation: float = limits["angle_rad"]
    positive(limits["max_age_ns"])
    if not np.isfinite([translation, rotation]).all() or min(translation, rotation) < 0:
        raise ValueError("Invalid stationarity policy")
    return bool(
        np.linalg.norm(a[:3, 3] - b[:3, 3]) <= translation and angle <= rotation
    )


@contextmanager
def authority(path: Path, installed: Record) -> Iterator[World]:
    """An installed survey seeds a new archive only, never replaces history."""
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with writer(path):
        yield World(path, installed)


class World:
    """Use authority() to hold the lease. No database work per exposure."""

    def __init__(self, path: Path, installed: Record) -> None:
        self.path: Path = path
        self.installation: str = installed["calibration"]
        self.survey: str = installed["survey"]
        self._accepted: set[tuple[str, str]] = set()
        self._epochs: dict[tuple[str, str], Record] = {}
        self._rail: bool = "rail" in installed
        self._last: dict[tuple[str, str], int] = {}
        self._observed: dict[tuple[str, str], int] = {}
        head: tuple[str, Record] | None = (
            recover(path, self._remember) if path.exists() else None
        )
        if head is None:
            snapshot: Record = {
                "format": FORMAT,
                "parent": None,
                "world": installed,
                "mounts": {},
            }
            head = (append_revision(path, snapshot), deepcopy(snapshot))
        self._activate(*head)

    def _remember(self, snapshot: Record) -> None:
        for camera, mount in snapshot["mounts"].items():
            self._accepted.add((camera, mount["support"]))
            self._epochs.setdefault(
                (camera, mount["epoch"]), {"pose": {"mean": mount["pose"]["mean"]}}
            )
            stream: tuple[str, str] = (camera, digest(mount["stream"]))
            self._last[stream] = max(self._last.get(stream, 0), mount["exposure_ns"])

    def _activate(self, key: str, snapshot: Record) -> None:
        self.revision: str = key
        self.snapshot: Record = snapshot
        self.world: Record = snapshot["world"]
        self.world_id: str = digest(self.world)
        self.attached: bool = (
            self.world["calibration"] == self.installation
            and self.world["survey"] == self.survey
        )
        self.quarantined: set[str] = set()
        self._streams: dict[str, Record] = {}
        self._support: dict[str, dict[str, int]] = {}
        self._remember(snapshot)

    def status(self) -> Record:
        return {
            "schema": "oasis.priors/1",
            "revision": self.revision,
            "world": self.world_id,
            "installation": self.installation,
            "survey": self.world["survey"],
            "attached": self.attached,
            "current": False,
            "quarantined": sorted(self.quarantined),
            "priors": {
                k: v
                for k, v in self.snapshot["mounts"].items()
                if self.attached and k not in self.quarantined
            },
        }

    def accept(self, decision: Record) -> str:
        """Local owner only. Each accepted change stores its supporting decision."""
        if (
            decision["schema"] != "oasis.accept/1"
            or decision["parent"] != self.revision
        ):
            raise ValueError("Unexpected decision version or parent")
        strings(decision["reviewer"], decision["evidence"], decision["clock"])
        positive(decision["stamp_ns"])
        action: str = decision["action"]
        world: Record = self.world
        mounts: Record = self.snapshot["mounts"].copy()
        if action == "rollback":
            _, previous = replay(self.path, decision["target"])
            world, mounts = previous["world"], previous["mounts"]
        elif action == "survey":
            world = decision["world"]
            mounts = {}
        elif action == "retire":
            del mounts[decision["camera"]]
        elif action in ("mount", "refine"):
            camera: str = decision["camera"]
            m: Record = deepcopy(decision["mount"])
            if "posterior" in m:
                raise ValueError("Expected an independent fit")
            validate_mount(world, camera, m, world_id=self.world_id)
            key: tuple[str, str] = (camera, digest(m["stream"]))
            if (camera, m["support"]) in self._accepted or m[
                "exposure_ns"
            ] <= self._last.get(key, 0):
                raise ValueError("Reused observation")
            if action == "refine":
                old: Record = mounts[camera]
                if (
                    camera in self.quarantined
                    or any(
                        old[k] != m[k]
                        for k in ("identity", "epoch", "parent", "stream", "limits")
                    )
                    or not compatible(old, m, old["limits"])
                    or not compatible(
                        self._epochs[camera, m["epoch"]], m, old["limits"]
                    )
                ):
                    raise ValueError("Relocation or recalibration requires a new epoch")
                if decision.get("combine") is True:
                    prior: Estimate = Estimate.read(
                        old["posterior"] if "posterior" in old else old["pose"]
                    )
                    fit: Estimate = Estimate.read(m["pose"])
                    if prior.unresolved or fit.unresolved:
                        raise ValueError("Cannot pool unresolved systematics")
                    for name, definition in old["sources"].items():
                        if m["sources"].setdefault(name, definition) != definition:
                            raise ValueError("Redefined shared error")
                    posterior: Estimate = condition(prior, residual(prior, fit))
                    m["posterior"] = posterior.record()
                    anchor: Record = self._epochs[camera, m["epoch"]]
                    if not compatible(anchor, {"pose": m["posterior"]}, old["limits"]):
                        raise ValueError("Posterior outside original epoch")
            elif (camera, m["epoch"]) in self._epochs:
                raise ValueError("Reused mount epoch")
            if self.deadline(m) < m["exposure_ns"]:
                raise ValueError("Expired physical support")
            compatible(m, m, m["limits"])
            mounts[camera] = m
        else:
            raise ValueError("Unknown acceptance")
        if self._rail and ("rail" not in world or "legacy" not in world):
            raise ValueError("Missing installation geometry")
        if world["calibration"] != self.installation or world["survey"] != self.survey:
            raise ValueError("Install the matching survey before acceptance")
        audit: Record = {
            k: v for k, v in decision.items() if k not in ("world", "mount")
        }
        snapshot: Record = {
            "format": FORMAT,
            "world": world,
            "parent": self.revision,
            "mounts": mounts,
            "decision": audit,
        }
        revision: str = append_revision(self.path, snapshot)
        blocked: set[str] = self.quarantined
        self._activate(revision, deepcopy(snapshot))
        if action in ("mount", "refine", "retire"):
            self.quarantined = blocked - {decision["camera"]}
        return revision

    def poll(self) -> bool:
        """Reviewers atomically rename a complete decision to <parent>.json."""
        path: Path = self.path.with_name(self.revision + ".json")
        if not path.is_file():
            return False
        self.accept(json.loads(path.read_bytes()))
        return True

    def deadline(self, mount: Record) -> int:
        """Effective visual validity is limited by every parent in the path."""
        stamp: int = mount["exposure_ns"]
        end: int = min(stamp + mount["limits"]["max_age_ns"], mount["until_ns"])
        name: str = mount["parent"]
        while name != "T0":
            node: Record = self.world["frames"][name]
            if node.get("stamp_ns") is not None:
                if (
                    node["clock"] != mount["stream"]["clock"]
                    or node["stamp_ns"] > stamp
                ):
                    raise ValueError("Parent not valid at exposure")
                if node.get("until_ns") is not None:
                    end = min(end, node["until_ns"])
            name = node["parent"]
        return end

    def confirm(self, row: Record, start_ns: int, now_ns: int) -> Estimate:
        """Return the fresh visual fit in T0 only for this exposure."""
        camera: str = row["camera"]
        m: Record = row["mount"]
        positive(start_ns, now_ns, m["exposure_ns"])
        stamp: int = m["exposure_ns"]
        if (
            row["revision"] != self.revision
            or not self.attached
            or camera in self.quarantined
            or not start_ns < stamp <= now_ns
        ):
            raise ValueError("Inactive or stale confirmation")
        old: Record = self.snapshot["mounts"][camera]
        limits: Record = old["limits"]
        stream: Record = m["stream"]
        key: tuple[str, str] = (camera, digest(stream))
        if (
            stamp <= max(self._last.get(key, 0), self._observed.get(key, 0))
            or now_ns - stamp > limits["max_age_ns"]
            or stream["clock"] != "ROS"
            or m["receipt_clock"] != "ROS"
            or not stamp <= m["receipt_ns"] <= now_ns <= m["until_ns"]
        ):
            raise ValueError("Stale, repeated or foreign clock")
        if (
            any(
                old[k] != m[k]
                for k in ("epoch", "identity", "parent", "world", "survey")
            )
            or m["limits"] != limits
            or stream != self._streams.get(camera, stream)
            or m["state"] in ("moving", "settling")
        ):
            self.quarantined.add(camera)
            raise ValueError("Changed mount or stream")
        validate_mount(self.world, camera, m, world_id=self.world_id)
        if now_ns > self.deadline(m):
            raise ValueError("Expired physical support")
        for prior in self.snapshot["mounts"].values():
            for name, definition in m["sources"].items():
                if prior["sources"].get(name, definition) != definition:
                    raise ValueError("Contradictory shared factors")
        recent: dict[str, int] = {
            k: t
            for k, t in self._support.get(camera, {}).items()
            if now_ns - t <= limits["max_age_ns"]
        }
        if (camera, m["support"]) in self._accepted or m["support"] in recent:
            raise ValueError("Repeated support")
        if not compatible(
            {"pose": old["posterior"] if "posterior" in old else old["pose"]}, m, limits
        ) or not compatible(self._epochs[camera, m["epoch"]], m, limits):
            self.quarantined.add(camera)
            raise ValueError("Displaced camera")
        self._streams[camera] = deepcopy(stream)
        self._observed[key] = stamp
        recent[m["support"]] = stamp
        self._support[camera] = recent
        return resolve(self.world, m["parent"]).compose(Estimate.read(m["pose"]))
