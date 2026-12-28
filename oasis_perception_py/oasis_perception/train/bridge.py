# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Derive the 28 December construction from the last registered T0 survey."""

from __future__ import annotations

import argparse
import json
from hashlib import sha256
from pathlib import Path

import numpy as np

from .coordinates import BRICK_MM
from .coordinates import PLATE_MM
from .coordinates import calibration
from .model import WHEELS_MM
from .track import Track


PARENT: str = "bb1c92f5d2411e35483aaaef3dfbe7ede386767ee49f06edb1416b1c3c04a326"
EDITION: str = "T0-20261228-bridge-1"


def rebuild(parent: Path, target: Path) -> None:
    """Operator heights above tabletop in mm. Never rewrite the survey input."""
    if (
        sha256(parent.read_bytes()).hexdigest() != PARENT
        or parent.resolve() == target.resolve()
    ):
        raise ValueError("Expected the pre-bridge T0 survey and separate output")
    data: dict[str, np.ndarray] = calibration(parent, "track")
    joints: np.ndarray = data["joints"]
    original: np.ndarray = joints[:, 2].copy()
    joints[[77, 78, 0, 1, 2, 3, 4], 2] = BRICK_MM
    joints[5, 2] = PLATE_MM
    # Both planes at every disturbed seam, including unchanged endpoints
    data["contact_residual"][[76, 77, 78, *range(7)]] = 0
    # Add a conditional reassembly sensitivity to the old registration.
    # Historical 0.8 mm bedding per rebuilt support and one 0.06 mm
    # common plate scale per changed plate. J78 reuses the J0 draw.
    delta: np.ndarray = (joints[:, 2] - original) / PLATE_MM
    bedding: np.ndarray = np.eye(len(delta))[:, [77, 0, 1, 2, 3, 4, 5]]
    bedding[-1] = bedding[0]
    extra: np.ndarray = 0.8**2 * (bedding @ bedding.T) + 0.06**2 * np.outer(
        delta, delta
    )
    data["construction_z_cov_mm2"] = extra
    data["covariance"][:, 2, 2] += extra.diagonal()
    data["edition"] = np.array(EDITION)
    data["parent_sha256"] = np.array(PARENT)
    data["construction"] = np.array(
        "Operator underside. XY and bank carried. Sag, twist and relocation unresolved."
    )
    np.savez_compressed(target, allow_pickle=False, **data)


def controller(path: Path) -> bytes:
    """Compact periodic contact knots and XY Hermite derivatives for Station."""
    track: Track = Track(path)
    return (
        json.dumps(
            {
                "schema": "oasis.rail/1",
                "survey": sha256(path.read_bytes()).hexdigest(),
                "wheels_mm": WHEELS_MM,
                "s_mm": track.along.tolist(),
                "xyz_mm": track.contact_centers.tolist(),
                "derivative": track.plan_derivative.tolist(),
                "turn_rad": track.turn.tolist(),
            },
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        )
        + "\n"
    ).encode()


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("track", type=Path)
    parser.add_argument("controller", type=Path)
    args: argparse.Namespace = parser.parse_args()
    rebuild(args.parent, args.track)
    args.controller.write_bytes(controller(args.track))


if __name__ == "__main__":
    main()
