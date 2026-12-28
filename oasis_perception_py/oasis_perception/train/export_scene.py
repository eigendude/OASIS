################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Export the surveyed rails and mesh for the native HUD components."""

from __future__ import annotations

import argparse
import json
from hashlib import sha256
from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.spatial import Spec

from .coordinates import BASE_FRAME
from .coordinates import DATUM
from .coordinates import TRACK_18
from .coordinates import calibration
from .coordinates import rotate_covariance
from .landmarks import Layout
from .landmarks import desks
from .landmarks import original
from .landmarks import resolve
from .landmarks import station_board
from .model import Face
from .model import boxcar
from .track import Track


def hallway_landmarks(
    config: Path, track: Track, tags: np.ndarray, indices: dict[int, int]
) -> tuple[np.ndarray, np.ndarray]:
    """Tie rectified AprilTag rays to the extrinsic fitted to the rails, in mm."""
    reference: dict[str, list] = json.loads(
        (config / "hallway_corners.json").read_text()
    )
    ids: list[int] = [indices[int(key)] for key in reference]
    pixels: np.ndarray = np.asarray(list(reference.values())).reshape(-1, 2)
    k: np.ndarray = track.k
    ok, r, t = cv.solvePnP(tags[ids].reshape(-1, 3), pixels, k, None)
    if not ok:
        raise ValueError("Unusable Hallway reference")
    # Put the global survey in the reference optical frame. For the four
    # visible prints use the measured rays and the fitted corner depths.
    xyz: np.ndarray = tags @ cv.Rodrigues(r)[0].T + t.ravel()
    rays: np.ndarray = np.c_[pixels, np.ones(len(pixels))] @ np.linalg.inv(k).T
    xyz[ids] = rays.reshape(-1, 4, 3) * xyz[ids, :, 2:]
    # The rail bundle adjusted the Hallway transform independently. Keep
    # that registration and express the camera-specific landmarks in T0.
    world: np.ndarray = np.linalg.inv(track.hallway)
    optical: np.ndarray = np.eye(4)
    optical[:3, :3] = cv.Rodrigues(r)[0]
    optical[:3, 3] = t.ravel()
    # The print and tags share a wall. Map both into the rail registration.
    return xyz.reshape(-1, 3) @ world[:3, :3].T + world[:3, 3], world @ optical


def export(
    config: Path, surveys: Path, target: Path, reference: Path | None = None
) -> None:
    """Convert the December 18 survey bundle into SI, retaining correlations."""
    tags: Path = surveys / "falcon-tag-survey/20261218-201145/survey.json"
    registration: Path = surveys / "boxcar-20261218/registration.json"
    covariance: Path = surveys / "track-survey-20261218/covariance.npz"
    tag_data: dict = json.loads(tags.read_text())["gaussian"]
    config_data: Spec = json.loads((config / "room.json").read_text())
    reg: dict = json.loads(registration.read_text())
    # Station observes the print directly. Its side-view rail fit and the
    # room tag bundle have independent registration errors.
    mount: Path = surveys / "station-camera-pose/20261218-193928/pose.json"
    board: np.ndarray = np.array(
        json.loads(mount.read_text())["board_to_opencv_camera"]
    )
    board[:3, 3] *= 0.001
    track: Track = Track(config / "track.npz")
    fixed: np.ndarray = track.from_survey @ np.array(reg["board_to_world"])
    faces: list[Face] = boxcar()
    fs: cv.FileStorage = cv.FileStorage(str(target), cv.FILE_STORAGE_WRITE)
    if not fs.isOpened():
        raise OSError(target)
    try:
        rig: dict[str, np.ndarray] = calibration(
            config / "boxcar.npz", "boxcar", track.from_survey
        )
        source_track: Path = covariance.with_name("track.npz")
        if sha256(source_track.read_bytes()).hexdigest() != TRACK_18:
            raise ValueError("Expected December 18 covariance registration")
        with np.load(source_track) as archive, np.load(covariance) as cov:
            # Cross-joint blocks belong to the pre-refinement registration.
            # Undo its axes and check all 79 marginals against the refined fit.
            joint_cov: np.ndarray = rotate_covariance(
                cov["world"], archive["world"][:3, :3].T
            )
            joint_cov[2::3, 2::3] += track.extra_z
            # Local heights share the J1 reference in each construction draw
            local: np.ndarray = cov["J1"].copy()
            relative: np.ndarray = np.eye(len(track.along))
            relative[:, 1] -= 1
            local[2::3, 2::3] += relative @ track.extra_z @ relative.T
            fs.write(
                "track_sha256", sha256((config / "track.npz").read_bytes()).hexdigest()
            )
            blocks: np.ndarray = np.stack(
                [joint_cov[i : i + 3, i : i + 3] for i in range(0, 237, 3)]
            )
            if not np.allclose(blocks, track.covariance, atol=1e-8, rtol=1e-10):
                raise ValueError("Inconsistent joint covariance")
            fs.write("format", "oasis.train/2")
            fs.write("joint_origin", "underside")
            fs.write("contact_residual", track.contact_residual * 0.001)
            fs.write("contact_covariance", joint_cov * 1e-6)
            fs.write("frame", BASE_FRAME)
            fs.write("datum", DATUM)
            fs.write(
                "rails",
                np.c_[
                    track.along * 0.001,
                    track.joints * 0.001,
                    track.plan_derivative,
                    track.bank,
                    track.turn,
                ],
            )
            fs.write(
                "local_cov",
                np.stack(
                    [local[i : i + 3, i : i + 3] for i in range(0, 237, 3)]
                ).reshape(-1, 9)
                * 1e-6,
            )
            for name, pose in (
                ("from_print", track.from_survey),
                ("hallway", track.hallway),
            ):
                metric: np.ndarray = pose.copy()
                metric[:3, 3] *= 0.001
                fs.write(name, metric)
            fs.write("station_k", rig["station_k"])
            fs.write("station_d", rig["station_d"].reshape(1, 5))
            # Preserve Station's measured side-view geometry after the rail fit
            station: np.ndarray = np.linalg.inv(rig["station"])
            station[:3, 3] *= 0.001
            fs.write("station", station)
            fs.write("station_from_board", board)
            fs.write("hallway_k", track.k)
            observed: Layout = original(rig)
            indices: dict[int, int] = {
                e["id"]: i for i, e in enumerate(observed.records)
            }
            rows: list[int] = [
                3 * tag_data["id_order"].index(str(t)) + j
                for t in indices
                for j in range(3)
            ]
            observed.covariance = (
                rotate_covariance(
                    np.array(tag_data["board_covariance_mm2"])[np.ix_(rows, rows)],
                    fixed[:3, :3],
                )
                * 1e-6
            )
            landmarks, alignment = hallway_landmarks(
                config, track, rig["optical_tags"], indices
            )
            observed.hallway = landmarks.reshape(-1, 4, 3) * 0.001
            hallway_board: np.ndarray = alignment @ fixed
            hallway_board[:3, 3] *= 0.001
            # Avoid solver-version drift in a rail-only rebuild
            if reference is not None:
                previous: cv.FileStorage = cv.FileStorage(
                    str(reference), cv.FILE_STORAGE_READ
                )
                try:
                    points: np.ndarray = (
                        previous.getNode("hallway_tags").mat().reshape(-1, 4, 3)
                    )
                    panel: np.ndarray = previous.getNode("hallway_board").mat()
                    if not np.allclose(
                        points, observed.hallway, rtol=0, atol=1e-7
                    ) or not np.allclose(panel, hallway_board, rtol=0, atol=1e-7):
                        raise ValueError("Hallway reference changed")
                    observed.hallway = points
                    hallway_board = panel
                finally:
                    previous.release()
            resolve(config_data, observed).write(fs)
            fs.write("hallway_board", hallway_board)
            fs.write("falcon_k", np.array(reg["rectified_falcon_intrinsics"]))
        fixed[:3, 3] *= 0.001
        fs.write("optical_board", fixed)
        mount_pose = station_board(config_data, fixed)
        fs.write("board", mount_pose.matrix)
        fs.write("board_cov", mount_pose.covariance)
        fs.write("survey_board", int(config_data["checkerboard"].get("survey", False)))
        fs.write("desks", desks(config_data))
        fs.write("vertices", np.vstack([pts for pts, _ in faces]) * 0.001)
        fs.write(
            "faces", np.array([[len(pts), *color] for pts, color in faces], np.int32)
        )
    finally:
        fs.release()


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    for name in ("config", "surveys", "target"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--reference", type=Path)
    args: argparse.Namespace = parser.parse_args()
    export(args.config, args.surveys, args.target, args.reference)


if __name__ == "__main__":
    main()
