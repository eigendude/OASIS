################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Rebuild the Falcon gauge calibration from measured Station exposures."""

import argparse
import csv
from itertools import groupby
from pathlib import Path

import cv2
import numpy as np
from oasis_perception.battery_gauge.detector import APERTURE_GRID
from oasis_perception.battery_gauge.detector import HOUSING_GRID
from oasis_perception.battery_gauge.detector import PITCH_SAMPLES
from oasis_perception.battery_gauge.detector import housing_channel
from oasis_perception.battery_gauge.detector import sample_pixels


def fit_emitter(patches: list[np.ndarray], bars: int) -> np.ndarray:
    """Recover one LED's image from a known row of identical lit emitters."""
    # A single LED has support out to 1.5 pitches. At four samples per pitch
    # its footprint spans 13 columns. The last column of the design matrix
    # fits a uniform background separately for each row along the stroke.
    columns: int = APERTURE_GRID.shape[1]
    support: int = columns - 3 * PITCH_SAMPLES
    design: np.ndarray = np.zeros((columns, support + 1))
    design[:, -1] = 1
    for slot in range(bars):
        start: int = slot * PITCH_SAMPLES
        design[start : start + support, :support] += np.eye(support)

    # Penalize second differences at unit weight to smooth subpixel camera
    # noise while fitting the median illumination-normalized aperture
    smooth: np.ndarray = np.pad(np.diff(np.eye(support), n=2, axis=0), ((0, 0), (0, 1)))
    observed: np.ndarray = np.median(patches, axis=0).T
    target: np.ndarray = np.pad(observed, ((0, len(smooth)), (0, 0)))
    coefficients: np.ndarray = np.linalg.lstsq(
        np.vstack((design, smooth)), target, rcond=None
    )[0]
    return np.maximum(coefficients[:-1].T, 0).astype(np.float32)


def calibrate(samples: Path, captures: Path, output: Path) -> None:
    """Write housing references, projection bases and single-LED footprints."""
    housings: list[list[np.ndarray]] = []
    emitters: list[np.ndarray] = []
    bases: list[np.ndarray] = []
    with samples.open(newline="") as source:
        for _, group in groupby(csv.DictReader(source), key=lambda row: row["view"]):
            rows: list[dict[str, str]] = list(group)
            first: dict[str, str] = rows[0]
            fixed: tuple[str, ...] = (
                "pitch_x",
                "pitch_y",
                "stroke_x",
                "stroke_y",
                "bars",
            )
            if any(row[key] != first[key] for row in rows for key in fixed):
                raise ValueError(
                    "Each view requires one projection and one confirmed bar count"
                )
            if not 1 <= int(first["bars"]) <= 4:
                raise ValueError("Emitter calibration requires one to four lit bars")
            basis: np.ndarray = np.array(
                [
                    [float(first["pitch_x"]), float(first["pitch_y"])],
                    [float(first["stroke_x"]), float(first["stroke_y"])],
                ],
                dtype=np.float32,
            )
            bases.append(basis)
            housing: list[np.ndarray] = []
            patches: list[np.ndarray] = []
            for row in rows:
                path: Path = captures / row["sequence"] / (row["stamp_ns"] + ".jpg")
                image: np.ndarray | None = cv2.imread(str(path))
                if image is None:
                    raise ValueError(f"Cannot read calibration frame {path}")
                origin: np.ndarray = np.array(
                    [float(row["first_x"]), float(row["first_y"])], dtype=np.float32
                )
                housing.append(
                    sample_pixels(housing_channel(image), HOUSING_GRID + origin)
                )
                aperture: np.ndarray = sample_pixels(
                    image[:, :, 1], APERTURE_GRID @ basis + origin
                ).astype(np.float32)
                patches.append(
                    (aperture - aperture.min()) / max(float(np.ptp(aperture)), 1)
                )
            housings.append(housing)
            emitters.append(fit_emitter(patches, int(first["bars"])))
    np.savez_compressed(
        output,
        housing=np.concatenate(housings),
        housing_counts=np.array([len(view) for view in housings]),
        emitter=np.stack(emitters),
        basis=np.stack(bases),
    )


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "samples", type=Path, help="CSV of annotated native image coordinates"
    )
    parser.add_argument(
        "captures", type=Path, help="directory containing the named JPEG sequences"
    )
    parser.add_argument("output", type=Path, help="output .npz calibration")
    args: argparse.Namespace = parser.parse_args()
    calibrate(args.samples, args.captures, args.output)
