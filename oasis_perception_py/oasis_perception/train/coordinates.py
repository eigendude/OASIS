################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Wall datum and frozen December 19 rail registration. Homogeneous translations in mm."""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np


PLATE_MM: float = 3.2
BRICK_MM: float = 9.6
SLEEPER_MM: float = PLATE_MM
RAIL_MM: float = 2 * PLATE_MM
RUNNING_HEIGHT_MM: float = SLEEPER_MM + RAIL_MM

BASE_FRAME: str = "T0"
# Surveyed J0 is (-128, 0, -6.4) in the old level J1 frame. Its single
# support plate plus rail depth put the tabletop 12.8 mm below that point.
# The wall is Y=0. Freeze the original J0 station along +X, setting
# J0..J30 at the requested nominal 180 mm offset toward Station.
WALL_OFFSET_MM: float = 180.0
DATUM: str = "wall-180mm"
T0_FROM_LEVEL: np.ndarray = np.eye(4)
T0_FROM_LEVEL[:3, 3] = [128.0, WALL_OFFSET_MM, 19.2]
T0_FROM_LEVEL.setflags(write=False)
# Untagged files have mixed frames. Only these sealed editions are known.
TRACK_18: str = "b821ee5279eefb89b45a5c3bfb25d954fa75af90fcaf059b212a31d4b3f798bc"
TRACK_19: str = "127f25879a52202edc4a087b8f2247ab0e28f85d04af178309ed1a973ab4aa8e"
RIG: str = "c0a391d118761d7eec471aeb0e8171b40180959d4a8781e133ecd21c35d0325f"


def rigid(pose: np.ndarray) -> np.ndarray:
    """Reject non-finite, reflected or non-rigid extrinsics."""
    if pose.shape != (4, 4):
        raise ValueError("Expected a 4x4 survey transform")
    rotation: np.ndarray = pose[:3, :3]
    if (
        not np.isfinite(pose).all()
        or not np.array_equal(pose[3], [0, 0, 0, 1])
        or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0)
        or np.linalg.det(rotation) < 0
    ):
        raise ValueError("Invalid survey transform")
    return pose


def from_archive(frame: str, from_print: np.ndarray) -> np.ndarray:
    """T0 from an explicitly identified historical parent, in mm."""
    if frame == BASE_FRAME:
        return np.eye(4)
    if frame == "WORLD":
        return rigid(from_print)
    if frame in ("J1", "J1_base"):
        pose: np.ndarray = T0_FROM_LEVEL.copy()
        if frame == "J1_base":
            pose[2, 3] -= RUNNING_HEIGHT_MM
        return pose
    raise ValueError(f"Unknown archive frame {frame!r}")


def rotate_covariance(covariance: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """Rotate every XYZ block at unchanged physical points, including cross terms."""
    if covariance.ndim != 2 or covariance.shape[0] % 3 or covariance.shape[1] % 3:
        raise ValueError("Expected XYZ covariance blocks")
    left: np.ndarray = np.kron(np.eye(covariance.shape[0] // 3), rotation)
    right: np.ndarray = np.kron(np.eye(covariance.shape[1] // 3), rotation)
    return left @ covariance @ right.T


def joint_axes(
    joints: np.ndarray,
    turn: np.ndarray,
    bank: np.ndarray,
    index: int,
    *,
    incoming: bool = False,
) -> np.ndarray:
    """Track axes at a piece end. A grade break has two distinct normals."""
    if not 0 <= index < len(joints):
        raise IndexError(index)
    i: int = (index - int(incoming)) % (len(joints) - 1)
    # Build a rigid plane around the surveyed 3D chord. The physical
    # tangent rotates half the signed R40 bend about that plane's normal.
    forward: np.ndarray = joints[i + 1] - joints[i]
    forward /= np.linalg.norm(forward)
    left: np.ndarray = np.cross([0, 0, 1], forward)
    left /= np.linalg.norm(left)
    left = left * np.cos(bank[i]) + np.cross(forward, left) * np.sin(bank[i])
    half: float = float(turn[i]) * (0.5 if incoming else -0.5)
    c, s = np.cos(half), np.sin(half)
    return np.column_stack(
        (c * forward + s * left, c * left - s * forward, np.cross(forward, left))
    )


def running_offsets(
    joints: np.ndarray,
    turn: np.ndarray,
    bank: np.ndarray,
) -> np.ndarray:
    """Meet both local rail-top planes at their nearest common point."""
    offsets: np.ndarray = np.empty_like(joints, dtype=float)
    for i in range(len(joints)):
        a: np.ndarray = joint_axes(joints, turn, bank, i, incoming=True)[:, 2]
        b: np.ndarray = joint_axes(joints, turn, bank, i)[:, 2]
        # The displacement has dot product h with each unit normal.
        scale: float = float(1 + a @ b)
        if scale < 1e-10:
            raise ValueError("Opposed rail normals")
        offsets[i] = (a + b) * (RUNNING_HEIGHT_MM / scale)
    return offsets


def calibration(
    path: Path, kind: str, survey: np.ndarray | None = None
) -> dict[str, np.ndarray]:
    """Read tagged T0 files or convert known historical archives in memory."""
    with np.load(path) as source:
        data: dict[str, np.ndarray] = {key: source[key] for key in source.files}
    version: str = f"oasis.{kind}/2"
    if "format" in data or "frame" in data:
        if (
            str(data.get("format")) != version
            or str(data.get("frame")) != BASE_FRAME
            or str(data.get("datum")) != DATUM
            or (kind == "track" and str(data.get("joint_origin")) != "underside")
        ):
            raise ValueError("Incompatible calibration frame or format")
        if survey is not None and not np.array_equal(data["from_print"], survey):
            raise ValueError("Mismatched print registration")
        return data
    digest: str = sha256(path.read_bytes()).hexdigest()
    if kind == "track" and digest in (TRACK_18, TRACK_19):
        transform: np.ndarray = T0_FROM_LEVEL @ np.linalg.inv(rigid(data.pop("world")))
        axes: np.ndarray = transform[:3, :3]
        data["from_print"] = transform
        # This edition surveyed wheel contacts vertically above the supports.
        # Infer support heights only here, at the historical ingestion boundary.
        contacts: np.ndarray = data["joints"] + T0_FROM_LEVEL[:3, 3]
        data["joints"] = contacts - [0.0, 0.0, RUNNING_HEIGHT_MM]
        # Exact zero at the tabletop, preserving nonzero survey deviations.
        z: np.ndarray = data["joints"][:, 2]
        z[np.abs(z) < 1e-12] = 0.0
        # The sealed railway layout in oasis_control.train.track, in order.
        pieces: str = (
            "S" * 30
            + "L" * 10
            + "RR"
            + "S" * 8
            + "RRLLLLRR"
            + "S" * 8
            + "RR"
            + "L" * 10
        )
        bends: dict[str, int] = {"L": 1, "S": 0, "R": -1}
        data["turn"] = np.array([bends[p] for p in pieces + pieces[0]]) * (np.pi / 8)
        data["joint_origin"] = np.array("underside")
        data["hallway"] = data["hallway"] @ np.linalg.inv(T0_FROM_LEVEL)
        data["covariance"] = axes @ data["covariance"] @ axes.T
        # The historical survey defines no banking. Store radians about +X.
        data["bank"] = np.zeros(len(data["along"]))
        # Retain the measured curve at transitions. This residual belongs to
        # this survey only. New construction starts with zero residuals.
        offsets: np.ndarray = running_offsets(
            data["joints"], data["turn"], data["bank"]
        )
        data["contact_residual"] = contacts - (data["joints"] + offsets)
    elif kind == "boxcar" and digest == RIG and survey is not None:
        data["from_print"] = survey
        data["optical_tags"] = data.pop("world_tags") @ survey[:3, :3].T + survey[:3, 3]
        # Only the sealed historical file used ID as its array index.
        data["survey_ids"] = np.arange(len(data["optical_tags"]))
        data["survey_families"] = np.full(len(data["optical_tags"]), "tag36h11")
        data["station"] = data["station"] @ np.linalg.inv(T0_FROM_LEVEL)
        # Superseded by the rail fit. Never substitute the preliminary transform.
        del data["world_track"]
    else:
        raise ValueError(f"Ambiguous untagged {kind} calibration")
    data.update(
        format=np.array(version), frame=np.array(BASE_FRAME), datum=np.array(DATUM)
    )
    return data


def main() -> None:
    """Convert a matched survey pair without rewriting either original."""
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args: argparse.Namespace = parser.parse_args()
    track: dict[str, np.ndarray] = calibration(args.source / "track.npz", "track")
    rig: dict[str, np.ndarray] = calibration(
        args.source / "boxcar.npz", "boxcar", track["from_print"]
    )
    args.destination.mkdir()
    layout: Path = args.source / "room.json"
    if layout.exists():
        (args.destination / layout.name).write_bytes(layout.read_bytes())
    np.savez_compressed(args.destination / "track.npz", allow_pickle=False, **track)
    np.savez_compressed(args.destination / "boxcar.npz", allow_pickle=False, **rig)


if __name__ == "__main__":
    main()
