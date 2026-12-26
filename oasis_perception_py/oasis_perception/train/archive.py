################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read observer sidecars and convert optical/v2 text on a new path."""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

from .coordinates import BASE_FRAME
from .coordinates import from_archive
from .coordinates import rigid
from .coordinates import rotate_covariance
from .evidence import Trace
from .track import Track


class ObserverFrames:
    """Read a sealed JSONL calibration event with its original NPZ pair."""

    def __init__(
        self, event: Trace, config: Path, landmarks: Path | None = None
    ) -> None:
        schema: int = event["schema"]
        frames: dict[int, str] = {1: "world", 2: "J1_base", 3: BASE_FRAME}
        if (
            event["event"] != "calibration"
            or schema not in frames
            or event.get("frame", "world") != frames[schema]
        ):
            raise ValueError("Unknown observer calibration")
        for name in ("track.npz", "boxcar.npz"):
            if (
                event["hashes"][name]
                != sha256((config / name).read_bytes()).hexdigest()
            ):
                raise ValueError("Wrong observer calibration archive")
        if (
            schema == 3
            and event["hashes"].get("landmarks")
            != sha256((landmarks or config / "room.json").read_bytes()).hexdigest()
        ):
            raise ValueError("Wrong observer landmark map")
        track: Track = Track(config / "track.npz")
        self.frame: str = frames[schema]
        self.transform: np.ndarray = from_archive(
            "WORLD" if schema == 1 else self.frame, track.from_survey
        )
        # Station used the historical contact grid in both old editions.
        station: np.ndarray = rigid(np.array(event["station"], dtype=float))
        self.station: np.ndarray = (
            station @ np.linalg.inv(from_archive("J1", track.from_survey))
            if schema < 3
            else station
        )

    def optical(self, matrix: np.ndarray) -> np.ndarray:
        """Falcon registration event, optical from T0 in mm."""
        return rigid(matrix) @ np.linalg.inv(self.transform)

    def pose(
        self, frame: str, matrix: np.ndarray, covariance: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """Global ROS camera pose and fixed-axis covariance, in SI."""
        if frame != self.frame or covariance.shape != (6, 6):
            raise ValueError("Incompatible observer pose")
        metric: np.ndarray = self.transform.copy()
        metric[:3, 3] *= 0.001
        return metric @ rigid(matrix), rotate_covariance(covariance, metric[:3, :3])


def lens_row(row: str, source: str, track: Track) -> str:
    """Preserve clocks, mask, intrinsics and all non-spatial events verbatim."""
    if source not in ("v2-print", "v2-level", "v3"):
        raise ValueError("Specify the recording's optical trace edition")
    fields: list[str] = row.split()
    if len(fields) < 3:
        raise ValueError("Incomplete optical trace")
    if fields[2] != "lens":
        return row
    # Sequence, emit ns, kind, exposure ns, source, pose ns, mask, fisheye,
    # K[9], D[5], optical transform[16], covariance[36], and frame in v3.
    if source == "v3":
        if len(fields) != 75 or fields[-1] != BASE_FRAME:
            raise ValueError("Expected a T0 lens")
        values_t0: np.ndarray = np.asarray(fields[8:-1], dtype=float)
        if not np.isfinite(values_t0).all():
            raise ValueError("Invalid lens values")
        rigid(values_t0[14:30].reshape(4, 4))
        return row
    if len(fields) != 74:
        raise ValueError("Expected a legacy 66-element lens")
    values: np.ndarray = np.asarray(fields[8:], dtype=float)
    if not np.isfinite(values).all():
        raise ValueError("Invalid lens values")
    # Both v2 editions store optical-from-level-J1 in metres. The earlier
    # covariance alone uses print axes. The camera centre does not change.
    to_world: np.ndarray = from_archive("J1", track.from_survey)
    to_world[:3, 3] *= 0.001
    # Legacy OpenCV inversions can leave a few ulps in the homogeneous
    # row. Normalize only this padding before validating the rigid pose.
    legacy: np.ndarray = values[14:30].reshape(4, 4)
    if np.allclose(legacy[3], [0, 0, 0, 1], atol=1e-14, rtol=0):
        legacy[3] = [0, 0, 0, 1]
    optical: np.ndarray = rigid(legacy) @ np.linalg.inv(to_world)
    covariance: np.ndarray = values[30:].reshape(6, 6)
    if source == "v2-print":
        covariance = rotate_covariance(covariance, track.from_survey[:3, :3])
    transformed: np.ndarray = np.r_[optical.ravel(), covariance.ravel()]
    return (
        " ".join(fields[:22] + [format(x, ".17g") for x in transformed] + [BASE_FRAME])
        + "\n"
    )


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("track", type=Path, help="Matching track.npz")
    parser.add_argument("edition", choices=("v2-print", "v2-level"))
    parser.add_argument("original", type=Path)
    parser.add_argument("converted", type=Path)
    args: argparse.Namespace = parser.parse_args()
    track: Track = Track(args.track)
    with args.original.open() as old, args.converted.open("x") as new:
        for row in old:
            new.write(lens_row(row, args.edition, track))


if __name__ == "__main__":
    main()
