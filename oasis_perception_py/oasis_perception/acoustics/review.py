################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Attach only audio falling within each chapter's original exposure clock."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.recording import Segment
from oasis_perception.acoustics.recording import load
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.report import points
from oasis_perception.acoustics.report import report
from oasis_perception.acoustics.spectrum import analyze


FPS: int = 15
Chapter = dict[str, str]


def study_chapters(root: Path) -> list[Chapter]:
    """Read the 1080p continuous lap study's frame and session indexes."""
    chapters: list[Chapter] = []
    end: int = 0
    for item in json.loads((root / "timeline.json").read_text()):
        name: str = item["run"]
        frames: list[dict[str, Any]] = json.loads((root / f"{name}.json").read_text())
        zero: int = frames[0]["frame_ns"]
        if round(item["offset"] * FPS) != end:
            raise ValueError("Study timeline disagrees with rendered chapter offset")
        end += round((frames[-1]["frame_ns"] - zero) * FPS / 1e9) + 1
        chapters.append(
            {
                "source": name,
                "local_zero_ns": str(zero),
                "end_frame": str(end),
                "session": str(root / name / "data" / "sessions" / item["session"]),
            }
        )
    return chapters


def locate(root: Path, cameras: Path, chapter: Chapter) -> Path | None:
    name: str = chapter["source"]
    if chapter.get("session"):
        return root / chapter["session"]
    paths: list[Path] = [root / name, cameras / name, root / "sessions" / name, root]
    paths.extend((root / name / "data" / "sessions").glob("*"))
    matches: set[Path] = {
        p.resolve() for p in paths if (p / "microphone/audio.jsonl").is_file()
    }
    if len(matches) > 1:
        raise ValueError("Ambiguous audio archives. Supply the session column")
    return next(iter(matches), None)


def soundtrack(
    root: Path,
    cameras: Path,
    chapters: list[Chapter],
    folder: Path,
    reference: Path | None = None,
) -> tuple[np.ndarray, list[list[object]]] | None:
    # All chapter boundaries are integral at 48 kHz and 15 fps
    per_frame: int = RATE // FPS
    pcm: np.ndarray | None = None
    data: list[list[object]] = []
    start: int = 0
    for number, chapter in enumerate(chapters):
        end: int = int(chapter["end_frame"])
        zero: int = int(chapter["local_zero_ns"])
        try:
            session: Path | None = locate(root, cameras, chapter)
            if session is None or not (session / "microphone/audio.jsonl").exists():
                continue
            segments: list[Segment] = load(session)
            if pcm is None:
                pcm = np.zeros(int(chapters[-1]["end_frame"]) * per_frame, dtype="<i2")
            for segment in segments:
                segment.mix(pcm[start * per_frame : end * per_frame], zero)
            rows, spectra = analyze(
                session, segments, folder / f"chapter-{number + 1}", reference
            )
            data.extend(
                points(
                    rows,
                    spectra,
                    zero,
                    start / FPS,
                    (end - start) / FPS,
                    chapter["source"],
                )
            )
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print(f"Acoustic chapter {number + 1} unavailable: {exc}", file=sys.stderr)
        finally:
            start = end
    return (pcm, data) if pcm is not None else None


def attach(
    video: Path,
    output: Path,
    root: Path,
    cameras: Path,
    chapters: list[Chapter],
    reference: Path | None = None,
    template: Path | None = None,
) -> bool:
    """Retain a playable video even if optional analysis or muxing fails."""
    folder: Path = output.with_suffix(".acoustics")
    result: tuple[np.ndarray, list[list[object]]] | None = soundtrack(
        root, cameras, chapters, folder, reference
    )
    if result is None:
        return False
    pcm, data = result
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        audio: Path = Path(temp) / "audio.wav"
        combined: Path = Path(temp) / "review.mp4"
        listening_copy(audio, pcm)
        subprocess.run(
            [
                "ffmpeg",
                "-nostdin",
                "-loglevel",
                "error",
                "-i",
                str(video),
                "-i",
                str(audio),
                "-map",
                "0:v:0",
                "-map",
                "1:a:0",
                "-c:v",
                "copy",
                "-c:a",
                "aac",
                "-b:a",
                "128k",
                "-movflags",
                "+faststart",
                str(combined),
            ],
            check=True,
        )
        combined.replace(output)
    report(
        output.with_suffix(".acoustics.html"), output, len(pcm) / RATE, data, template
    )
    return True
