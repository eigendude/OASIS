################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read legacy T0 exports without modifying survey or installing a new map."""

from __future__ import annotations

from contextlib import ExitStack
from hashlib import sha256
from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.spatial import Room
from oasis_perception.spatial import transform
from oasis_perception.train.coordinates import DATUM
from oasis_perception.train.coordinates import running_offsets
from oasis_perception.train.landmarks import Layout
from oasis_perception.train.landmarks import from_corners

from .archive import Record
from .archive import resolve
from .archive import validate_estimate
from .archive import validate_world
from .factors import Estimate
from .factors import root
from .rail import Track


def _file(stack: ExitStack, path: Path, version: str) -> cv.FileStorage:
    fs: cv.FileStorage = cv.FileStorage(str(path), cv.FILE_STORAGE_READ)
    stack.callback(fs.release)
    if (
        not fs.isOpened()
        or fs.getNode("format").string() != version
        or fs.getNode("frame").string() != "T0"
        or fs.getNode("datum").string() != DATUM
    ):
        raise ValueError("Unsupported T0 input")
    return fs


def _unknown(mean: np.ndarray, reason: str) -> Estimate:
    return Estimate(mean, unresolved=frozenset([reason]))


def _frame(kind: str, local: Estimate, evidence: str, parent: str = "T0") -> Record:
    return {
        "kind": kind,
        "parent": parent,
        "local": local.record(),
        "evidence": evidence,
        "stamp_ns": None,
        "until_ns": None,
        "corrections": {},
    }


def _delta(
    node: Record, view: str, physical: np.ndarray, optical: np.ndarray, revision: str
) -> None:
    delta: Estimate = _unknown(
        np.linalg.inv(physical) @ optical, view + " optical bias"
    )
    node["corrections"][view] = {
        "delta": delta.record(),
        "evidence": revision,
        "calibration": revision,
    }


def _source(world: Record, prefix: str, columns: int) -> str:
    key: str = prefix + "/" + world["calibration"]
    world["sources"][key] = {
        "columns": columns,
        "evidence": world["evidence"],
        "kind": "model",
    }
    return key


def _room(fs: cv.FileStorage, room: cv.FileStorage, world: Record) -> None:
    frames: Record = world["frames"]
    evidence: str = world["evidence"]
    revision: str = world["calibration"]
    wall = Room({"frame": "T0"}).frame("W0")
    assert wall is not None
    frames["W0"] = _frame("surface", _unknown(wall.matrix, "wall flatness"), evidence)
    if not room.getNode("w1_plane").empty():
        plane: np.ndarray = room.getNode("w1_plane").mat().ravel()
        n: np.ndarray = plane[:3]
        x: np.ndarray = np.cross([0, 0, 1], n)
        w1: np.ndarray = np.eye(4)
        w1[:3, 0] = x / np.linalg.norm(x)
        w1[:3, 1] = np.cross(n, w1[:3, 0])
        w1[:3, 2] = n
        w1[:3, 3] = -plane[3] * n
        frames["W1"] = _frame("surface", _unknown(w1, "wall plane survey"), evidence)
    for i, row in enumerate(room.getNode("desks").mat()):
        frames[f"desk/{i}"] = _frame(
            "structure",
            _unknown(transform(row[:3], row[3:]), "desk placement"),
            evidence,
        )

    board: np.ndarray = room.getNode("board").mat()
    cov: np.ndarray = room.getNode("board_cov").mat()
    if cov.shape != (6, 6):
        raise ValueError("Invalid board covariance")
    physical: Estimate = _unknown(board, "print standoff and mounting")
    if np.any(cov):
        physical.factors[_source(world, "board", 6)] = root(cov)
    original: bool = bool(room.getNode("survey_board").real())
    # A custom binary lacks the board's parent metadata
    parent: str = "W0" if original and room is fs else "T0"
    node: Record = _frame(
        "landmark", resolve(world, parent).inverse().compose(physical), evidence, parent
    )
    frames["board"] = node
    if original:
        for key in ("optical", "hallway"):
            _delta(node, key, board, fs.getNode(key + "_board").mat(), revision)
        _delta(
            node,
            "station",
            board,
            fs.getNode("station").mat() @ fs.getNode("station_from_board").mat(),
            revision,
        )
    layout: Layout = Layout.read(room)
    world["prints"] = layout.records
    if not layout.records:
        return
    if layout.poses is None or layout.poses.shape != (6 * len(layout.records),) * 2:
        raise ValueError("Invalid joint tag covariance")
    # Match Scene::Scene legacy symmetry tolerance before taking the root
    if np.max(abs(layout.poses - layout.poses.T)) > 1e-10:
        raise ValueError("Asymmetric legacy tag covariance")
    basis: np.ndarray = root((layout.poses + layout.poses.T) / 2)
    source: str = _source(world, "prints", len(basis))
    for i, info in enumerate(layout.records):
        if not info["valid"]:
            continue
        name: str = f'{info["family"]}/{info["id"]}'
        if name in frames:
            raise ValueError("Duplicate print")
        pose: np.ndarray = from_corners(layout.physical[i])
        value: Estimate = Estimate(
            pose,
            {source: basis[6 * i : 6 * i + 6]},
            frozenset(["scale, mounting and optical systematics"]),
        )
        parent = info["surface"] if info["surface"] in frames else "T0"
        node = _frame(
            "landmark",
            resolve(world, parent).inverse().compose(value),
            evidence,
            parent,
        )
        frames[name] = node
        node["reference"] = bool(info["reference"])
        for view, corners in [
            ("physical", layout.physical[i]),
            ("optical", layout.optical[i]),
            ("hallway", layout.hallway[i]),
        ]:
            view_pose: np.ndarray = from_corners(corners)
            # Preserve measured nonplanarity in the local print axes
            local: np.ndarray = (corners - view_pose[:3, 3]) @ view_pose[:3, :3]
            if view == "physical":
                node["corners_m"] = local.tolist()
            else:
                _delta(node, view, pose, view_pose, revision)
                node["corrections"][view]["corners_m"] = local.tolist()


def load(scene: Path, override: Path | None = None) -> Record:
    """Explicit file inputs only. Preserve calibration identity and raw support."""
    with ExitStack() as stack:
        fs: cv.FileStorage = _file(stack, scene, "oasis.train/2")
        room: cv.FileStorage = (
            _file(stack, override, "oasis.landmarks/1") if override else fs
        )
        if fs.getNode("joint_origin").string() != "underside":
            raise ValueError("Unknown rail datum")
        evidence: str = sha256(scene.read_bytes()).hexdigest()
        if override:
            evidence += "/" + sha256(override.read_bytes()).hexdigest()
        world: Record = {
            "frame": "T0",
            "survey": fs.getNode("track_sha256").string(),
            "calibration": evidence,
            "evidence": evidence,
            "sources": {},
            "frames": {},
        }
        _room(fs, room, world)
        rails: np.ndarray = fs.getNode("rails").mat()
        residual: np.ndarray = fs.getNode("contact_residual").mat()
        cov: np.ndarray = fs.getNode("contact_covariance").mat()
        if (
            rails.shape != (79, 8)
            or residual.shape != (79, 3)
            or cov.shape != (237, 237)
            or not np.allclose(cov[:3], cov[-3:], atol=1e-10, rtol=0)
        ):
            raise ValueError("Invalid contact survey")
        source: str = _source(world, "contacts", 237)
        # The joint and camera share J1. Never add the marginal again.
        world["rail"] = {
            "rows": rails.tolist(),
            "residual_m": residual.tolist(),
            "source": source,
            "basis": root(cov).tolist(),
            "local_cov": fs.getNode("local_cov").mat().tolist(),
        }
        world["legacy"] = {
            key: fs.getNode(key).mat().tolist()
            for key in (
                "station",
                "station_k",
                "station_d",
                "hallway",
                "hallway_k",
                "falcon_k",
                "from_print",
            )
        }
        validate_world(world)
        return world


def track(world: Record) -> Track:
    """Recover physical contact knots from the archived underside survey."""
    rail: Record = world["rail"]
    a: np.ndarray = np.array(rail["rows"], float)
    c: np.ndarray = np.array(rail["basis"], float)
    r: np.ndarray = np.array(rail["residual_m"], float)
    if (
        a.shape != (79, 8)
        or c.shape != (237, 237)
        or r.shape != (79, 3)
        or not all(np.isfinite(v).all() for v in (a, c, r))
        or not np.allclose(a[0, 1:], a[-1, 1:])
        or not np.allclose(r[0], r[-1])
        or not np.allclose(c[:3], c[-3:], atol=1e-9)
    ):
        raise ValueError("Inconsistent rail geometry or seam")
    xyz: np.ndarray = a[:, 1:4]
    centres: np.ndarray = xyz + running_offsets(xyz * 1000, a[:, 7], a[:, 6]) / 1000 + r
    contacts: list[Estimate] = [
        Estimate(
            p,
            {rail["source"]: c[3 * i : 3 * i + 3]},
            frozenset(["as-built errors and camera correlation"]),
        )
        for i, p in enumerate(centres[:-1])
    ]
    validate_estimate(contacts[0].record(), 3, world["sources"])
    slopes: list[Estimate] = [_unknown(p, "slope") for p in a[:-1, 4:6]]
    banks: list[Estimate] = [_unknown(p, "bank") for p in a[:-1, 6:7]]
    return Track(
        a[:, 0], contacts + contacts[:1], slopes + slopes[:1], banks + banks[:1]
    )


def registered(world: Record, name: str, view: str | None = None) -> Estimate:
    """Add shared J1 translation once to a conditional landmark.

    Rotation is unresolved unless provided by an explicit generation.
    The native angle floor is not a measured distribution.
    """
    pose: Estimate = resolve(world, name, view)
    source: str = world["rail"]["source"]
    if source in pose.factors:
        raise ValueError("Duplicate alignment")
    pose.factors[source] = np.vstack(
        (np.asarray(world["rail"]["basis"])[3:6], np.zeros((3, 237)))
    )
    pose.unresolved |= {"J1 angular alignment"}
    return pose
