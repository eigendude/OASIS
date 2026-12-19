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


def export(config: Path, surveys: Path, target: Path) -> None:
    """Convert the December 18 survey bundle into SI, retaining correlations."""
    tags: Path = surveys / "falcon-tag-survey/20261218-201145/survey.json"
    registration: Path = surveys / "boxcar-20261218/registration.json"
    covariance: Path = surveys / "track-survey-20261218/covariance.npz"
    tag_data: dict = json.loads(tags.read_text())["gaussian"]
    assert tag_data["id_order"][:10] == [str(i) for i in range(10)]
    reg: dict = json.loads(registration.read_text())
    rotation: np.ndarray = np.array(reg["board_to_world"])[:3, :3]
    # Remove common WORLD translation before propagating tag center errors
    relative: np.ndarray = np.eye(30)
    relative[:, :3] -= np.tile(np.eye(3), (10, 1))
    jac: np.ndarray = np.kron(np.eye(10), rotation) @ relative
    centers: np.ndarray = (
        jac @ np.array(tag_data["board_covariance_mm2"])[:30, :30] @ jac.T
    )
    faces: list[Face] = boxcar()
    fs: cv.FileStorage = cv.FileStorage(str(target), cv.FILE_STORAGE_WRITE)
    if not fs.isOpened():
        raise OSError(target)
    try:
        with np.load(config / "track.npz") as data, np.load(
            config / "boxcar.npz"
        ) as rig, np.load(covariance) as cov:
            fs.write(
                "rails",
                np.c_[data["along"] * 0.001, data["joints"] * 0.001, data["deriv"]],
            )
            fs.write("world_cov", data["covariance"].reshape(-1, 9) * 1e-6)
            fs.write(
                "local_cov",
                np.stack(
                    [cov["J1"][i : i + 3, i : i + 3] for i in range(0, 237, 3)]
                ).reshape(-1, 9)
                * 1e-6,
            )
            for name in ("world", "hallway"):
                transform: np.ndarray = data[name]
                transform[:3, 3] *= 0.001
                fs.write(name, transform)
            fs.write("hallway_k", data["hallway_k"])
            fs.write("falcon_k", np.array(reg["rectified_falcon_intrinsics"]))
            fs.write("tags", rig["world_tags"].reshape(-1, 3) * 0.001)
            fs.write("tag_cov", centers * 1e-6)
        for source, key in (
            ("world_from_station_camera", "station"),
            ("board_to_world", "board"),
        ):
            fixed: np.ndarray = np.array(reg[source])
            fixed[:3, 3] *= 0.001
            fs.write(key, fixed)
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
