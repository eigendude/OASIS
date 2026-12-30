################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Append-only world revisions. Reading never confirms a camera."""

from __future__ import annotations

import argparse
import fcntl
import json
import sqlite3
from collections.abc import Callable
from collections.abc import Iterator
from contextlib import closing
from contextlib import contextmanager
from hashlib import sha256
from pathlib import Path
from typing import Any

import numpy as np

from .factors import Estimate


def encode(data: dict[str, Any]) -> bytes:
    return json.dumps(
        data, allow_nan=False, sort_keys=True, separators=(",", ":")
    ).encode()


# Canonical JSON values in the offline interchange
Record = dict[str, Any]
FORMAT: str = "oasis.world/1"


def digest(data: Record) -> str:
    return sha256(encode(data)).hexdigest()


def strings(*values: Any) -> None:
    if not all(isinstance(v, str) and v.strip() for v in values):
        raise ValueError("Missing identity or evidence")


def positive(*values: Any) -> None:
    if not all(type(v) is int and v > 0 for v in values):
        raise ValueError("Expected positive integer")


def validate_estimate(value: Record, size: int, sources: Record) -> Estimate:
    x: Estimate = Estimate.read(value)
    if x.mean.shape != ((4, 4) if size == 6 else (size,)):
        raise ValueError("Incorrect state dimension")
    if not isinstance(value["unresolved"], list):
        raise ValueError("Expected unresolved source list")
    strings(*x.unresolved)
    if not x.unresolved and not any(np.any(a) for a in x.factors.values()):
        raise ValueError("Missing uncertainty declaration")
    for key, a in x.factors.items():
        if key not in sources or a.shape[1] != sources[key]["columns"]:
            raise ValueError("Unbound latent coordinates")
    return x


def resolve(world: Record, name: str, view: str | None = None) -> Estimate:
    """Resolve one physical path. Apply only an explicitly requested delta."""
    chain: list[Estimate] = []
    seen: set[str] = set()
    if view is not None:
        chain.append(Estimate.read(world["frames"][name]["corrections"][view]["delta"]))
    while name != "T0":
        if name in seen or name not in world["frames"]:
            raise ValueError("Missing or cyclic mount")
        seen.add(name)
        node: Record = world["frames"][name]
        chain.append(Estimate.read(node["local"]))
        name = node["parent"]
    pose: Estimate = Estimate(np.eye(4))
    for link in reversed(chain):
        pose = pose.compose(link)
    return pose


def validate_sources(sources: Record) -> None:
    for key, info in sources.items():
        strings(key, info["evidence"])
        positive(info["columns"])
        if info["kind"] not in ("measurement", "model", "calibration", "construction"):
            raise ValueError("Unclassified source")


def validate_world(world: Record) -> None:
    strings(world["survey"], world["calibration"], world["evidence"])
    if world["frame"] != "T0" or not world["frames"] or "T0" in world["frames"]:
        raise ValueError("Invalid T0 graph")
    sources: Record = world["sources"]
    validate_sources(sources)
    for key, node in world["frames"].items():
        strings(key, node["parent"], node["evidence"])
        validate_estimate(node["local"], 6, sources)
        if node["kind"] not in ("surface", "landmark", "mount", "structure"):
            raise ValueError("Invalid physical kind")
        resolve(world, key)
        for view, correction in node.get("corrections", {}).items():
            strings(view, correction["evidence"], correction["calibration"])
            validate_estimate(correction["delta"], 6, sources)
        if node.get("stamp_ns") is not None:
            positive(node["stamp_ns"])
            strings(node["clock"])
        if node.get("until_ns") is not None:
            positive(node["until_ns"])
            if not node.get("stamp_ns") or node["until_ns"] < node["stamp_ns"]:
                raise ValueError("Invalid survey interval")
    if "rail" in world:
        from .survey import track

        track(world)


def validate_mount(
    world: Record, camera: str, mount: Record, *, world_id: str | None = None
) -> None:
    identity: Record = mount["identity"]
    strings(
        camera,
        identity["device"],
        identity["lens"],
        identity["calibration"],
        identity["grid"],
        mount["epoch"],
        mount["support"],
        mount["parent"],
    )
    if mount["survey"] != world["survey"] or mount["world"] != (
        world_id or digest(world)
    ):
        raise ValueError("Wrong installation")
    resolve(world, mount["parent"])
    positive(identity["width"], identity["height"])
    sources: Record = world["sources"] | mount["sources"]
    validate_sources(mount["sources"])
    if any(sources[k] != v for k, v in world["sources"].items()):
        raise ValueError("Changed shared factor definition")
    validate_estimate(mount["pose"], 6, sources)
    if "posterior" in mount:
        validate_estimate(mount["posterior"], 6, sources)
    lens: Estimate = Estimate.read(identity["intrinsics"])
    if lens.size not in (4, 8, 9) or min(lens.mean[:2]) <= 0:
        raise ValueError("Invalid optical model")
    validate_estimate(identity["intrinsics"], lens.size, sources)
    stream: Record = mount["stream"]
    strings(
        stream["boot"], stream["clock"], stream["generation"], mount["receipt_clock"]
    )
    positive(
        mount["exposure_ns"],
        mount["observed_ns"],
        mount["receipt_ns"],
        mount["until_ns"],
    )
    if (
        mount["observed_ns"] != mount["exposure_ns"]
        or mount["until_ns"] < mount["exposure_ns"]
        or (
            mount["receipt_clock"] == stream["clock"]
            and not mount["exposure_ns"] <= mount["receipt_ns"] <= mount["until_ns"]
        )
    ):
        raise ValueError("Invalid exposure interval")
    if mount["kind"] != "independent-full" or mount["state"] != "validated":
        raise ValueError("Unqualified mount")
    if not mount["residuals_px"]:
        raise ValueError("Missing visual evidence")
    for site, r in mount["residuals_px"].items():
        strings(site)
        if np.shape(r) != (2,) or not np.isfinite(r).all():
            raise ValueError("Invalid residual vector")


def validate(snapshot: Record) -> None:
    if snapshot["format"] != FORMAT:
        raise ValueError("Unsupported archive")
    world: Record = snapshot["world"]
    validate_world(world)
    definitions: Record = world["sources"].copy()
    devices: set[str] = set()
    for camera, mount in snapshot["mounts"].items():
        device: str = mount["identity"]["device"]
        if device in devices:
            raise ValueError("Camera appears twice")
        devices.add(device)
        validate_mount(world, camera, mount)
        for key, info in mount["sources"].items():
            if definitions.setdefault(key, info) != info:
                raise ValueError("Inconsistent cross-camera factor")
    encode(snapshot)


def _history(
    db: sqlite3.Connection,
    revision: str | None,
    visit: Callable[[Record], None] | None = None,
) -> tuple[str, Record] | None:
    last: tuple[str, Record] | None = None
    for key, raw in db.execute("SELECT id,body FROM revisions ORDER BY rowid"):
        data: Record = json.loads(raw)
        if key != digest(data) or data["parent"] != (last[0] if last else None):
            raise ValueError("Corrupt world history")
        validate(data)
        if visit is not None:
            visit(data)
        last = (key, data)
        if revision == key:
            return last
    if revision is not None:
        raise KeyError(revision)
    return last


def recover(
    path: Path, visit: Callable[[Record], None] | None = None
) -> tuple[str, Record] | None:
    """Owner startup only. Let SQLite roll back a hot journal before replay."""
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=rw", uri=True)) as db:
        if not db.execute(
            "SELECT 1 FROM sqlite_master WHERE name='revisions'"
        ).fetchone():
            return None
        return _history(db, None, visit)


def replay(path: Path, revision: str | None = None) -> tuple[str, Record]:
    """Read-only exact revision and ancestry, or the latest committed prior."""
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        result: tuple[str, Record] | None = _history(db, revision)
        if not result:
            raise ValueError("Empty world archive")
        return result


@contextmanager
def writer(path: Path) -> Iterator[None]:
    """One owner for the entire runtime, including offline importers."""
    with Path(str(path.resolve()) + ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def append_revision(path: Path, data: Record) -> str:
    """Called with the writer lock held after verified recovery."""
    raw: bytes = encode(data)
    validate(json.loads(raw))
    key: str = sha256(raw).hexdigest()
    with closing(sqlite3.connect(path)) as db, db:
        db.execute("PRAGMA synchronous=FULL")
        db.execute("PRAGMA fullfsync=ON")
        db.execute("BEGIN IMMEDIATE")
        db.execute(
            "CREATE TABLE IF NOT EXISTS revisions(id TEXT PRIMARY KEY, body BLOB NOT NULL)"
        )
        last = db.execute(
            "SELECT id FROM revisions ORDER BY rowid DESC LIMIT 1"
        ).fetchone()
        if data["parent"] != (last[0] if last else None):
            raise ValueError("Stale world revision")
        db.execute("INSERT INTO revisions VALUES (?,?)", (key, raw))
        return key


def _commit(
    path: Path,
    parent: str | None,
    world: Record | None,
    camera: str = "",
    mount: Record | None = None,
) -> str:
    with writer(path):
        last: tuple[str, Record] | None = recover(path) if path.exists() else None
        if parent != (last[0] if last else None):
            raise ValueError("Stale world revision")
        mounts: Record = {}
        if world is None:
            if not last or mount is None:
                raise ValueError("Missing world or mount")
            world = last[1]["world"]
            mounts = last[1]["mounts"]
            if camera in mounts:
                old: Record = mounts[camera]
                if old["epoch"] == mount["epoch"]:
                    raise ValueError("New accepted mount requires a distinct epoch")
                if (
                    old["stream"] == mount["stream"]
                    and old["exposure_ns"] >= mount["exposure_ns"]
                ):
                    raise ValueError("Replayed camera evidence")
            mounts[camera] = mount
        data: Record = {
            "format": FORMAT,
            "parent": parent,
            "world": world,
            "mounts": mounts,
        }
        return append_revision(path, data)


def accept_survey(path: Path, parent: str | None, world: Record) -> str:
    """Explicit survey acceptance invalidates all previous camera priors."""
    return _commit(path, parent, world)


def accept_mount(path: Path, parent: str, camera: str, mount: Record) -> str:
    """Explicit acceptance of a reviewed epoch. Cannot edit the survey."""
    return _commit(path, parent, None, camera, mount)


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--revision")
    args: argparse.Namespace = parser.parse_args()
    key, snapshot = replay(args.file, args.revision)
    print(
        json.dumps(
            {
                "revision": key,
                "parent": snapshot["parent"],
                "world": digest(snapshot["world"]),
                "survey": snapshot["world"]["survey"],
                "priors": sorted(snapshot["mounts"]),
                "current": False,
            }
        )
    )


if __name__ == "__main__":
    main()
