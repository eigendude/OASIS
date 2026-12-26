################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Resolve a room description against the immutable optical survey."""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.spatial import Placement
from oasis_perception.spatial import Room
from oasis_perception.spatial import Spec

from .coordinates import BASE_FRAME
from .coordinates import DATUM


Key = tuple[str, int]


def key(family: str, number: int) -> Key:
    if not family or type(number) is not int or not 0 <= number <= 2147483647:
        raise ValueError("Invalid landmark identity")
    return ("tag" + family if family[0].isdigit() else family, number)


def from_corners(points: np.ndarray) -> np.ndarray:
    x: np.ndarray = points[1] - points[0]
    x /= np.linalg.norm(x)
    z: np.ndarray = np.cross(x, points[3] - points[0])
    z /= np.linalg.norm(z)
    frame: np.ndarray = np.eye(4)
    frame[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    frame[:3, 3] = points.mean(axis=0)
    return frame


def project_mount(frame: np.ndarray, surface: np.ndarray) -> np.ndarray:
    """Nearest in-plane rotation from both measured printed axes."""
    local: np.ndarray = np.linalg.inv(surface) @ frame
    c: float = local[0, 0] + local[1, 1]
    s: float = local[1, 0] - local[0, 1]
    if local[2, 2] < 0.9 or abs(local[2, 3]) > 0.06 or np.hypot(c, s) < 1e-10:
        raise ValueError("Survey disagrees with assigned mounting plane")
    local[:3, :3] = cv.Rodrigues(np.array([0.0, 0.0, np.arctan2(s, c)]))[0]
    local[2, 3] = 0.0
    return surface @ local


def square(matrix: np.ndarray, size: float) -> np.ndarray:
    local: np.ndarray = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (size * 0.5)
    return local @ matrix[:3, :2].T + matrix[:3, 3]


@dataclass
class Layout:
    records: list[Spec]
    physical: np.ndarray
    optical: np.ndarray
    hallway: np.ndarray
    covariance: np.ndarray
    poses: np.ndarray | None = None
    # Inward T0 normal and offset in metres, absent on earlier maps
    w1_plane: np.ndarray | None = None

    @classmethod
    def read(cls, fs: cv.FileStorage) -> Layout:
        entries: cv.FileNode = fs.getNode("prints")
        records: list[Spec] = []
        for i in range(entries.size()):
            node: cv.FileNode = entries.at(i)
            records.append(
                {
                    k: (
                        node.getNode(k).string()
                        if node.getNode(k).isString()
                        else node.getNode(k).real()
                    )
                    for k in node.keys()
                }
            )
            records[-1]["id"] = int(records[-1]["id"])

        def matrix(name: str) -> np.ndarray:
            if not records:
                return np.empty((0, 4, 3))
            return fs.getNode(name).mat().reshape(len(records), 4, 3)

        return cls(
            records,
            matrix("tags"),
            matrix("optical_tags"),
            matrix("hallway_tags"),
            fs.getNode("tag_cov").mat() if records else np.empty((0, 0)),
            fs.getNode("pose_cov").mat() if records else None,
            (
                fs.getNode("w1_plane").mat()
                if not fs.getNode("w1_plane").empty()
                else None
            ),
        )

    def write(self, fs: cv.FileStorage) -> None:
        if self.w1_plane is not None:
            fs.write("w1_plane", self.w1_plane)
        fs.startWriteStruct("prints", cv.FileNode_SEQ)
        for record in self.records:
            fs.startWriteStruct("", cv.FileNode_MAP)
            for name, value in record.items():
                fs.write(name, value)
            fs.endWriteStruct()
        fs.endWriteStruct()
        if self.records:
            fs.write("tags", self.physical.reshape(-1, 3))
            fs.write("optical_tags", self.optical.reshape(-1, 3))
            fs.write("hallway_tags", self.hallway.reshape(-1, 3))
            fs.write("tag_cov", self.covariance)
            if self.poses is None:
                raise ValueError("Unresolved landmark covariance")
            fs.write("pose_cov", self.poses)


def original(bundle: dict[str, np.ndarray]) -> Layout:
    observed: np.ndarray = bundle["optical_tags"] * 0.001
    records: list[Spec] = [
        {"family": str(f), "id": int(i), "size_m": float(np.linalg.norm(q[1] - q[0]))}
        for f, i, q in zip(
            bundle["survey_families"], bundle["survey_ids"], observed, strict=True
        )
    ]
    return Layout(
        records,
        observed,
        observed,
        observed,
        np.zeros((3 * len(records), 3 * len(records))),
    )


def resolve(config: Spec, survey: Layout) -> Layout:
    if config.get("format") != "oasis.room/1":
        raise ValueError("Unknown room format")
    room: Room = Room(config)
    source: dict[Key, int] = {
        key(t["family"], t["id"]): i for i, t in enumerate(survey.records)
    }
    if len(source) != len(survey.records):
        raise ValueError("Ambiguous source survey")
    specs: list[Spec] = config["landmarks"]
    n: int = len(specs)
    physical: np.ndarray = np.zeros((n, 4, 3))
    optical: np.ndarray = np.zeros_like(physical)
    hall: np.ndarray = np.zeros_like(physical)
    cov: np.ndarray = np.zeros((3 * n, 3 * n))
    records: list[Spec] = []
    originals: dict[int, int] = {}
    placements: dict[int, Placement] = {}
    seen: set[Key] = set()
    for i, spec in enumerate(specs):
        identity: Key = key(spec["family"], spec["id"])
        if identity in seen:
            raise ValueError("Duplicate family and ID")
        seen.add(identity)
        tv: bool = spec.get("surface") == "tv_face"
        curled: bool = spec.get("original_corners", False)
        if spec.get("attachment") and (not tv or spec["attachment"] != "tv_sheet"):
            raise ValueError("Unknown attachment")
        if curled and (
            not tv
            or identity not in source
            or spec.get("attachment") != "tv_sheet"
            or any(t["curled"] for t in records)
            or [
                spec.get(k, 0)
                for k in ("u_m", "v_m", "standoff_m", "rotation_deg", "size_m")
            ]
            != [0.318, -0.435, -0.016, 0, 0.15126]
        ):
            raise ValueError("Remove original_corners for a new TV mount")
        valid: bool = True
        reference: bool = True
        if spec.get("survey"):
            if identity not in source or any(
                k in spec
                for k in (
                    "parent",
                    "xyz_m",
                    "rvec_rad",
                    "u_m",
                    "v_m",
                    "rotation_deg",
                    "standoff_m",
                    "size_m",
                )
            ):
                raise ValueError("A replacement mount must drop the survey flag")
            j: int = source[identity]
            originals[i] = j
            size: float = float(survey.records[j]["size_m"])
            optical[i] = survey.optical[j]
            hall[i] = survey.hallway[j]
            physical[i] = optical[i]
            if "surface" in spec:
                plane: Placement | None = room.frame(spec["surface"])
                if (
                    spec.get("status") != "confirmed"
                    or not plane
                    or not plane.reference
                ):
                    raise ValueError(
                        "Only confirmed static survey mounts may be constrained"
                    )
                physical[i] = square(
                    project_mount(from_corners(optical[i]), plane.matrix), size
                )
        else:
            size = float(spec["size_m"])
            place: Placement | None = room.place(spec, str(identity))
            # A dated moving pose can be evaluated by Room at its exposure.
            # A static map must never latch that observation indefinitely.
            if place and not place.reference:
                place = None
            valid = place is not None
            reference = bool(place and place.reference)
            if place:
                placements[i] = place
                physical[i] = optical[i] = hall[i] = square(place.matrix, size)
            elif curled:
                # Preserve the dated observation separately from the current TV.
                optical[i] = survey.optical[source[identity]]
                hall[i] = survey.hallway[source[identity]]
                physical[i] = optical[i]
                originals[i] = source[identity]
        if not np.isfinite(size) or size <= 0:
            raise ValueError("Invalid black edge")
        records.append(
            {
                "family": identity[0],
                "id": identity[1],
                "size_m": size,
                "surface": spec.get("surface", ""),
                "valid": int(valid),
                "reference": int(reference and not tv and spec.get("reference", True)),
                "television": int(tv),
                "curled": int(curled),
                "u": float(spec.get("u_m", 0)),
                "v": float(spec.get("v_m", 0)),
                "angle": float(np.deg2rad(spec.get("rotation_deg", 0))),
                "standoff": float(spec.get("standoff_m", 0)),
            }
        )
    for i, a in originals.items():
        for j, b in originals.items():
            cov[i * 3 : i * 3 + 3, j * 3 : j * 3 + 3] = survey.covariance[
                a * 3 : a * 3 + 3, b * 3 : b * 3 + 3
            ]
    for i, first in placements.items():
        for j, second in placements.items():
            cov[i * 3 : i * 3 + 3, j * 3 : j * 3 + 3] = first.cross(second)[:3, :3]
        if not np.any(cov[3 * i : 3 * i + 3, 3 * i : 3 * i + 3]):
            cov[3 * i : 3 * i + 3, 3 * i : 3 * i + 3] = np.eye(3) * 0.01**2
    poses: np.ndarray = np.zeros((n, 6, n, 6))
    for i, first in placements.items():
        for j, second in placements.items():
            poses[i, :, j, :] = first.cross(second)
    poses[:, :3, :, :3] = cov.reshape(n, 3, n, 3)
    for i in range(n):
        if not np.any(poses[i, 3:, i, 3:]):
            poses[i, 3:, i, 3:] = np.eye(3) * 0.025**2
    poses = poses.reshape(6 * n, 6 * n)
    layout: Layout = Layout(records, physical, optical, hall, cov, poses)
    # The wall persists even if all its prints are removed
    if "W1" in room.surfaces:
        wall: Placement | None = room.frame("W1")
        if wall and wall.reference:
            normal: np.ndarray = wall.matrix[:3, 2]
            layout.w1_plane = np.r_[normal, -normal @ wall.matrix[:3, 3]].reshape(1, 4)
    return layout


def station_board(config: Spec, observed: np.ndarray) -> Placement:
    """Resolve the calibrated Station pattern or a new physical mount."""
    room: Room = Room(config)
    spec: Spec = config["checkerboard"]
    if (spec["width_m"], spec["height_m"]) != (0.225, 0.175):
        raise ValueError("Station requires the calibrated 9 by 7 square print")
    if spec.get("survey"):
        if (
            set(spec) - {"survey", "surface", "width_m", "height_m", "status"}
            or spec.get("status") != "confirmed"
        ):
            raise ValueError("A replacement board must drop the survey flag")
        surface: Placement | None = room.frame(spec["surface"])
        if surface is None or not surface.reference:
            raise ValueError("Missing static board surface")
        return Placement(project_mount(observed, surface.matrix))
    pose: Placement | None = room.place(spec, "checkerboard")
    if pose is None or not pose.reference:
        raise ValueError("Station needs a stationary board")
    return pose


def desks(config: Spec) -> np.ndarray:
    """Adapt the three named furniture poses to the railway desk mesh."""
    room: Room = Room(config)
    rows: list[np.ndarray] = []
    for name in ("station_desk", "middle_desk", "far_desk"):
        frame: Placement | None = room.frame(name)
        if not frame or not frame.reference:
            raise ValueError(f"Missing desk pose {name}")
        rows.append(
            np.r_[frame.matrix[:3, 3], cv.Rodrigues(frame.matrix[:3, :3])[0].ravel()]
        )
    return np.vstack(rows)


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    for name in ("room", "survey", "output"):
        parser.add_argument(name, type=Path)
    args: argparse.Namespace = parser.parse_args()
    fs: cv.FileStorage = cv.FileStorage(str(args.survey), cv.FILE_STORAGE_READ)
    try:
        if (
            fs.getNode("format").string() != "oasis.train/2"
            or fs.getNode("frame").string() != BASE_FRAME
            or fs.getNode("datum").string() != DATUM
        ):
            raise ValueError("Expected T0 train survey")
        config: Spec = json.loads(args.room.read_text())
        layout: Layout = resolve(config, Layout.read(fs))
        board: Placement = station_board(config, fs.getNode("optical_board").mat())
        furniture: np.ndarray = desks(config)
    finally:
        fs.release()
    if args.output.exists():
        raise FileExistsError(args.output)
    target: cv.FileStorage = cv.FileStorage(str(args.output), cv.FILE_STORAGE_WRITE)
    try:
        if not target.isOpened():
            raise OSError(args.output)
        target.write("format", "oasis.landmarks/1")
        target.write("frame", BASE_FRAME)
        target.write("datum", DATUM)
        layout.write(target)
        target.write("board", board.matrix)
        target.write("board_cov", board.covariance)
        target.write("survey_board", int(config["checkerboard"].get("survey", False)))
        target.write("desks", furniture)
    finally:
        target.release()


if __name__ == "__main__":
    main()
