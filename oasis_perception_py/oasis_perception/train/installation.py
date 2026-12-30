# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Build a separate installation candidate in the frozen T0 wall datum."""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

from .bridge import controller
from .coordinates import PLATE_MM
from .coordinates import calibration
from .track import Track


def _changes(joints: np.ndarray, old: np.ndarray) -> np.ndarray:
    """Exact plate counts prevent tiny roundoff from adding bedding noise."""
    return np.rint((joints[:, 2] - old) / PLATE_MM)


PARENT: str = "bc58b82c8e9774ce307a1dc05cc27ff60be8e9322cbf3983f01f351e251dbdc5"
EDITION: str = "T0-20261230-straight-1"
# W0 to the sleeper edge plus half of its eight-stud width, mm
CENTER_MM: float = (17 + 4) * 8.0


def rebuild(parent: Path, target: Path) -> None:
    """Preserve plan closure. No new observation of the far turn is implied."""
    if (
        parent.resolve() == target.resolve()
        or sha256(parent.read_bytes()).hexdigest() != PARENT
    ):
        raise ValueError("Expected 28 December bridge and separate output")
    data: dict[str, np.ndarray] = calibration(parent, "track")
    joints: np.ndarray = data["joints"]
    # One rigid translation preserves the original R40 tangents and
    # seam lengths. Keep all room transforms and optical anchors fixed.
    joints[:, 1] += CENTER_MM - joints[0, 1]
    old: np.ndarray = joints[:, 2].copy()
    joints[:31, 2] = PLATE_MM * np.array([3] * 5 + [1] + [0] * 21 + [1, 3, 3, 1])
    joints[77:, 2] = 3 * PLATE_MM
    # Clear the old running-surface corrections on both planes of
    # every changed joint. Grade and bank are evaluated by Track.
    data["contact_residual"][26:32] = 0
    # Conditional sensitivity only, following bridge.py. Independent
    # bedding at each new support, common plate scale across both spans.
    # Amend the existing common column instead of counting it twice.
    plates: np.ndarray = _changes(joints, old)
    previous: np.ndarray = data["construction_z_cov_mm2"]
    # J5 changed by one plate in the parent. Recover the original signed
    # column from cross terms with a distinct changed support.
    scale: float = 0.06
    prior: np.ndarray = previous[:, 5].copy() / scale**2
    prior[5] = 1.0
    bedding: np.ndarray = np.diag((plates != 0).astype(float))
    extra: np.ndarray = 0.8**2 * bedding + scale**2 * (
        np.outer(plates, plates) + np.outer(prior, plates) + np.outer(plates, prior)
    )
    data["construction_z_cov_mm2"] = previous + extra
    data["covariance"][:, 2, 2] += extra.diagonal()
    data["edition"] = np.array(EDITION)
    data["parent_sha256"] = np.array(PARENT)
    data["construction"] = np.array(
        "Operator J0-J30 Y and underside, J77 underside. Return XY, J31 Z and "
        "bank carried. Systematic placement, sag and twist unresolved."
    )
    with target.open("xb") as output:
        np.savez_compressed(output, allow_pickle=False, **data)
    Track(target)


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("directory", type=Path)
    args: argparse.Namespace = parser.parse_args()
    args.directory.mkdir(exist_ok=False, parents=True)
    path: Path = args.directory / "track.npz"
    rebuild(args.parent, path)
    (args.directory / "rail.json").write_bytes(controller(path))


if __name__ == "__main__":
    main()
