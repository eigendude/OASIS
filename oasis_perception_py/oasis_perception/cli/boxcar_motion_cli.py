################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Export the camera-facing side edge from a timestamped raw camera clip."""

import argparse
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.boxcar import side_edge
from oasis_perception.motion.geometry import DEFAULT_FACE_MM


def measure(clip: Path, board: Path, output: Path, face_mm: float) -> None:
    """Keep gaps and lost observations in the output. Never fill forward."""
    view: SideView = SideView.calibrate(
        json.loads((clip / "intrinsics.json").read_text()), read_frame(board), face_mm
    )
    print(
        f"Reprojection RMS {view.residual_px:.3f} px, board depth {view.board_mm:.1f} mm",
        file=sys.stderr,
    )
    previous: int = 0
    with (clip / "frames.csv").open(newline="") as source, output.open(
        "x", newline=""
    ) as sink:
        writer = csv.writer(sink)
        writer.writerow(
            ("camera_ns", "received_ns", "interval_ms", "edge_px", "edge_mm")
        )
        for row in sorted(
            csv.DictReader(source), key=lambda item: int(item["camera_ns"])
        ):
            stamp: int = int(row["camera_ns"])
            if stamp <= previous:
                raise ValueError("Non-increasing frame time")
            frame: np.ndarray = read_frame(clip / f"{stamp}.jpg")
            edge: int | None = side_edge(view.rectify(frame))
            position: float | None = (
                view.horizontal_mm(edge) if edge is not None else None
            )
            writer.writerow(
                (
                    stamp,
                    row["received_ns"],
                    (stamp - previous) / 1e6 if previous else None,
                    edge,
                    position,
                )
            )
            previous = stamp


def read_frame(path: Path) -> np.ndarray:
    pixels: np.ndarray | None = cv2.imread(str(path))
    if pixels is None:
        raise ValueError(f"Missing or unreadable frame {path}")
    return pixels


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("board", type=Path, help="Unobstructed raw calibration frame")
    parser.add_argument("output", type=Path, help="New CSV file")
    parser.add_argument("--face-mm", type=float, default=DEFAULT_FACE_MM)
    args: argparse.Namespace = parser.parse_args()
    measure(args.clip, args.board, args.output, args.face_mm)


if __name__ == "__main__":
    main()
