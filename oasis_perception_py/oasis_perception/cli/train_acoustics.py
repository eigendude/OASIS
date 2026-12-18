################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Review a Station session or add its sound to a 15 fps study video."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.recording import Segment
from oasis_perception.acoustics.recording import load
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.report import points
from oasis_perception.acoustics.report import report
from oasis_perception.acoustics.report import summary
from oasis_perception.acoustics.review import attach
from oasis_perception.acoustics.review import study_chapters
from oasis_perception.acoustics.spectrum import analyze


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Session or study directory")
    parser.add_argument("output", type=Path, help="New report directory or study MP4")
    parser.add_argument(
        "--baseline", type=Path, help="Matched off.npy from an idle recording"
    )
    parser.add_argument(
        "--archive",
        action="store_true",
        help="Create a verified FLAC session copy instead of a report",
    )
    parser.add_argument("--samples", type=Path, help="Separate derived samples.jsonl")
    parser.add_argument("--video", type=Path, help="Original continuous lap study MP4")
    parser.add_argument(
        "--template", type=Path, help="Existing study HTML with embedded video"
    )
    args: argparse.Namespace = parser.parse_args()
    source: Path = args.source.resolve()
    output: Path = args.output
    if output.exists():
        parser.error("Choose a new destination")
    if args.archive:
        from oasis_perception.acoustics.lossless import archive

        archive(source / "microphone", output / "microphone")
        return
    if args.video:
        if not attach(
            args.video,
            output,
            source,
            source,
            study_chapters(source),
            args.baseline,
            args.template,
        ):
            parser.error("No audio archives for these chapters")
        return
    segments: list[Segment] = load(source)
    rows, spectra = analyze(source, segments, output, args.baseline, args.samples)
    zero: int = segments[0].stamp(0)
    duration: float = (segments[-1].stamp(len(segments[-1].samples)) - zero) / NS
    pcm: np.ndarray = np.zeros(round(duration * RATE), dtype="<i2")
    for segment in segments:
        segment.mix(pcm, zero)
    audio: Path = output / f"{source.name}.flac"
    listening_copy(audio, pcm)
    report(
        output / "index.html",
        audio,
        duration,
        points(rows, spectra, zero, 0, duration, source.name),
        details=summary(source, rows, spectra),
    )


if __name__ == "__main__":
    main()
