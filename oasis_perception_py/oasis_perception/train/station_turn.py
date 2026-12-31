################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Derive the Station return from the 168 mm straight and far bridge."""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

from .bridge import controller
from .coordinates import PLATE_MM
from .coordinates import calibration
from .track import Track


def rebuild(parent: Path, target: Path) -> None:
    """One more plate under J76. Preserve the existing J0/J78 identity."""
    if (
        target.resolve() == parent.resolve()
        or sha256(parent.read_bytes()).hexdigest() != PARENT
    ):
        raise ValueError("Expected the 168 mm straight survey and separate output")
    data: dict[str, np.ndarray] = calibration(parent, "track")
    data["joints"][76, 2] = 2 * PLATE_MM
    # Both changed pieces affect the rail-top intersections at three joints
    data["contact_residual"][75:78] = 0
    construction: np.ndarray = data["construction_z_cov_mm2"]
    # Reuse the existing shared plate-scale draw. J5 has one changed
    # plate and J76 has no earlier change. Their cross terms identify
    # the signed column without including the independent bedding at J5.
    shared: np.ndarray = construction[:, 5].copy()
    shared[5] = PLATE_SCALE_MM**2
    shared[76] = BEDDING_MM**2 + PLATE_SCALE_MM**2
    construction[76, :] = construction[:, 76] = shared
    data["covariance"][76, 2, 2] += shared[76]
    data["parent_sha256"] = np.array(PARENT)
    data["edition"] = np.array(EDITION)
    data["construction"] = np.array(
        "Operator absolute undersides mm J73-J75 3.2, J76 6.4, J77 and J0 9.6. "
        "Only J76 changed. Retain 168 mm straight, far bridge, XY and bank. "
        "Conditional bedding and shared plate scale. Sag, twist and placement unresolved."
    )
    with target.open("xb") as output:
        np.savez_compressed(output, allow_pickle=False, **data)
    Track(target)


PARENT: str = "6d17fcef937cebacbf295b4580f436770383c99eaa6bc3a444f6d5566993f246"
EDITION: str = "T0-20261230-station-turn-1"
# Conditional construction sensitivities in bridge.py, one sigma in mm
BEDDING_MM: float = 0.8
PLATE_SCALE_MM: float = 0.06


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
