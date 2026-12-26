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
from pathlib import Path

import cv2 as cv
import numpy as np

from .model import Face
from .model import boxcar
from .registration import transform
from .track import BASE_FRAME
from .track import Track


def hallway_landmarks(
    config: Path, track: Track, tags: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Tie rectified AprilTag rays to the extrinsic fitted to the rails, in mm."""
    reference: dict[str, list] = json.loads(
        (config / "hallway_corners.json").read_text()
    )
    ids: list[int] = [int(key) for key in reference]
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
    # that registration and express the camera-specific landmarks in J1_base.
    world: np.ndarray = track.world @ np.linalg.inv(track.hallway)
    optical: np.ndarray = np.eye(4)
    optical[:3, :3] = cv.Rodrigues(r)[0]
    optical[:3, 3] = t.ravel()
    # The print and tags share a wall. Map both into the rail registration.
    return xyz.reshape(-1, 3) @ world[:3, :3].T + world[:3, 3], world @ optical


def export(config: Path, surveys: Path, target: Path) -> None:
    """Convert the December 18 survey bundle into SI, retaining correlations."""
    tags: Path = surveys / "falcon-tag-survey/20261218-201145/survey.json"
    registration: Path = surveys / "boxcar-20261218/registration.json"
    covariance: Path = surveys / "track-survey-20261218/covariance.npz"
    tag_data: dict = json.loads(tags.read_text())["gaussian"]
    assert tag_data["id_order"][:10] == [str(i) for i in range(10)]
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
    # The board survey gives all ten print errors, including correlations.
    # The landmark publisher adds the common rail alignment exactly once.
    jac: np.ndarray = np.kron(np.eye(10), fixed[:3, :3])
    centers: np.ndarray = (
        jac @ np.array(tag_data["board_covariance_mm2"])[:30, :30] @ jac.T
    )
    faces: list[Face] = boxcar()
    fs: cv.FileStorage = cv.FileStorage(str(target), cv.FILE_STORAGE_WRITE)
    if not fs.isOpened():
        raise OSError(target)
    try:
        with np.load(config / "boxcar.npz") as rig, np.load(covariance) as cov:
            fs.write("frame", BASE_FRAME)
            fs.write("survey_axes", track.from_survey[:3, :3])
            fs.write(
                "rails",
                np.c_[track.along * 0.001, track.joints * 0.001, track.slope],
            )
            fs.write("world_cov", track.covariance.reshape(-1, 9) * 1e-6)
            fs.write(
                "local_cov",
                np.stack(
                    [cov["J1"][i : i + 3, i : i + 3] for i in range(0, 237, 3)]
                ).reshape(-1, 9)
                * 1e-6,
            )
            for name, pose in (("world", track.world), ("hallway", track.hallway)):
                metric: np.ndarray = pose.copy()
                metric[:3, 3] *= 0.001
                fs.write(name, metric)
            fs.write("station_k", rig["station_k"])
            fs.write("station_d", rig["station_d"].reshape(1, 5))
            # Preserve Station's measured side-view geometry after the rail fit
            station: np.ndarray = track.world @ np.linalg.inv(rig["station"])
            station[:3, 3] *= 0.001
            fs.write("station", station)
            fs.write("station_from_board", board)
            fs.write("hallway_k", track.k)
            landmarks, alignment = hallway_landmarks(config, track, rig["world_tags"])
            fs.write("hallway_tags", landmarks * 0.001)
            hallway_board: np.ndarray = alignment @ np.array(reg["board_to_world"])
            hallway_board[:3, 3] *= 0.001
            fs.write("hallway_board", hallway_board)
            fs.write("falcon_k", np.array(reg["rectified_falcon_intrinsics"]))
            corners: np.ndarray = transform(track.from_survey, rig["world_tags"])
            fs.write("tags", corners.reshape(-1, 3) * 0.001)
            fs.write("tag_cov", centers * 1e-6)
        fixed[:3, 3] *= 0.001
        fs.write("board", fixed)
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
    args: argparse.Namespace = parser.parse_args()
    export(args.config, args.surveys, args.target)


if __name__ == "__main__":
    main()
