################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Render a LEGO AI review from timestamped Station JPEGs and synchronized CSVs."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from bisect import bisect_right
from collections.abc import Iterator
from functools import lru_cache
from itertools import groupby
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from oasis_perception.acoustics.review import attach
from oasis_perception.motion.checkerboard import MISSING
from oasis_perception.motion.checkerboard import NS
from oasis_perception.motion.checkerboard import Detection
from oasis_perception.motion.checkerboard import Rectifier
from oasis_perception.motion.checkerboard import offline
from oasis_perception.motion.checkerboard import read_results
from oasis_perception.motion.checkerboard import review_states
from oasis_perception.motion.checkerboard import transitions
from oasis_perception.motion.edge import PANEL_ROW
from oasis_perception.motion.geometry import SIZE
from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont


# Phase 2D review layout and timing
FPS: int = 15
PANEL: tuple[int, int] = (792, 594)
ORIGIN: tuple[int, int] = (36, 60)
# Ramp the annotation over 200 ms on each side at the review frame rate
FADE_FRAMES: int = round(0.2 * FPS)
# Suppress checkerboard events on held pictures older than the review limit
HOLD_NS: int = 125_000_000
# Preserve the review's shadow lift without affecting offline detection
LUT: np.ndarray = np.rint(255 * (np.arange(256) / 255) ** 0.67).astype(np.uint8)
NAVY: str = "#0b1825"
WHITE: str = "#eef4fc"
MUTED: str = "#afc2d5"
MINT: str = "#5defce"
GOLD: str = "#ffd268"
RED: str = "#ffa68b"
Row = dict[str, str]
Crop = tuple[int, int, int, int]


def viewport(chapter: Row) -> Crop:
    """Return x, y, width and height in rectified SD pixels."""
    if not chapter.get("crop"):
        return (0, 0, *SIZE)
    x, y, w, h = map(int, chapter["crop"].split())
    if min(x, y) < 0 or min(w, h) <= 0 or x + w > SIZE[0] or y + h > SIZE[1]:
        raise ValueError("Crop must lie within the rectified image")
    return x, y, w, h


@lru_cache
def font(size: int, bold: bool) -> ImageFont.FreeTypeFont:
    for family in (
        "Arial Bold.ttf" if bold else "Arial.ttf",
        "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf",
    ):
        try:
            return ImageFont.truetype(family, size)
        except OSError:
            continue
    raise RuntimeError("Install Arial or DejaVu Sans")


def fades(events: list[str]) -> list[float]:
    """Fade only the artwork, never blend pictures or reuse a corner."""
    levels: list[float] = []
    for event, run in groupby(events):
        count: int = sum(1 for _ in run)
        for i in range(count):
            # One transparent frame lies just outside each end of the run
            distance: int = min(i + 1, count - i)
            levels.append(min(1.0, distance / (FADE_FRAMES + 1)) if event else 0.0)
    return levels


def edge_coverage(rows: list[Row], key: str) -> str:
    """Count tracked exposures once even when the review holds a picture."""
    detected: int = sum(bool(row.get(key)) for row in rows)
    return f"{detected} / {len(rows)} frames"


def compose(
    panel: np.ndarray,
    row: Row,
    chapter: Row,
    progress: float,
    state: str,
    lost_opacity: float,
    historical: bool,
    held: bool,
    crop: Crop,
) -> Image.Image:
    """Keep experiment readings separate from the source-stamped board result."""
    canvas: Image.Image = Image.new("RGB", (1280, 720), NAVY)
    canvas.paste(Image.fromarray(cv2.cvtColor(panel, cv2.COLOR_BGR2RGB)), ORIGIN)
    d: ImageDraw.ImageDraw = ImageDraw.Draw(canvas)

    def label(
        x: int,
        y: int,
        text: str,
        size: int = 20,
        color: str = WHITE,
        bold: bool = False,
    ) -> None:
        d.text((x, y), text, fill=color, font=font(size, bold))

    def value(key: str, fmt: str, scale: float = 1) -> str:
        return fmt % (float(row[key]) * scale) if row.get(key) else "—"

    label(36, 16, chapter.get("heading", "LEGO AI"), 22, GOLD, True)
    label(427, 16, chapter.get("label", chapter["source"]), 21, MUTED)
    label(860, 16, chapter.get("phase", "STATION REVIEW"), 19, MINT, True)
    label(860, 65, chapter["title"], 31, WHITE, True)
    label(
        860, 115, "STATION CAMERA    " + value("relative_s", "+%.2f s"), 18, MUTED, True
    )
    if held:
        label(1155, 116, "HELD", 16, MUTED, True)
    for y in (158, 361):
        d.line((860, y, 1243, y), fill="#34485a")
    for x, text, key, color in (
        (860, "TARGET", "requested_v", WHITE),
        (1057, "MEASURED", "measured_v", GOLD),
    ):
        label(x, 180, text, 17, MUTED, True)
        label(x, 209, value(key, "%+.2f V"), 33, color, True)
    for x, text, key in (
        (860, "STATION RMS", "station_mA"),
        (1057, "FAR RMS", "far_mA"),
    ):
        label(x, 272, text, 17, MUTED, True)
        label(x, 302, value(key, "%.0f mA"), 30, WHITE, True)
    label(860, 385, "NET SHIFT    /    RIGHT IS POSITIVE", 17, MUTED, True)
    label(860, 414, value("shift_right_mm", "%+.1f mm"), 38, MINT, True)
    if row.get("edge_px"):
        # The experiment records the stripe edge in the rectified SD view
        left, top, width, height = crop
        edge_x: float = float(row["edge_px"]) - left
        edge_y: float = float(chapter.get("edge_row") or PANEL_ROW) - top
        if 0 <= edge_x < width and 0 <= edge_y < height:
            xx: float = ORIGIN[0] + (edge_x + 0.5) * PANEL[0] / width - 0.5
            yy: float = ORIGIN[1] + (edge_y + 0.5) * PANEL[1] / height - 0.5
            d.ellipse((xx - 8, yy - 8, xx + 8, yy + 8), outline=MINT, width=3)
            d.line((xx, max(ORIGIN[1], yy - 50), xx, yy - 12), fill=MINT, width=2)
    board: str = {"error": "detector error", "missing": "no telemetry"}.get(
        state, state
    )
    label(860, 481, "Board    " + board, 23)
    # Preserve the historical unstamped Boolean as a separate readout
    if historical and row.get("log_state"):
        label(1070, 486, "Live log    " + row["log_state"], 17, MUTED)
    if chapter.get("compare_edges"):
        label(860, 525, "Original edge", 20, MUTED)
        label(1060, 525, chapter["original_coverage"], 20, RED, True)
        label(860, 558, "Revised edge", 20, MUTED)
        label(1060, 558, chapter["revised_coverage"], 20, MINT, True)
    else:
        label(860, 525, "Signed duty", 20, MUTED)
        label(1060, 525, value("duty", "%+.2f%%", 100))
        label(860, 558, row.get("state") or chapter.get("state", ""), 20, GOLD, True)
    label(
        860,
        602,
        "OFFLINE DETECTION" if historical else "RECORDED DETECTION",
        16,
        GOLD if historical else MINT,
        True,
    )
    label(860, 630, "Rectified view   /   brightness lifted", 18, MUTED)
    if lost_opacity:
        area: tuple[int, int, int, int] = (54, 78, 327, 119)
        background: Image.Image = canvas.crop(area)
        d.rounded_rectangle((54, 78, 326, 118), radius=6, fill=NAVY)
        label(68, 86, "CHECKERBOARD LOST", 20, RED, True)
        canvas.paste(Image.blend(background, canvas.crop(area), lost_opacity), area)
    label(36, 671, chapter.get("note", ""), 24, WHITE, True)
    d.rectangle((0, 715, round(1280 * progress), 719), fill=MINT)
    return canvas


def frames(
    cam: Path,
    rows: list[Row],
    chapter: Row,
    count: int,
    duration: float,
    historical: bool,
) -> Iterator[Image.Image]:
    camera: dict[str, Any] = json.loads((cam / "intrinsics.json").read_text())
    rect: Rectifier = Rectifier(camera)
    if rect.size != SIZE:
        raise ValueError("Expected Station SD footage")
    crop: Crop = viewport(chapter)
    x, y, w, h = crop
    stamps: list[int] = [int(row["camera_ns"]) for row in rows]
    if not stamps or stamps != sorted(set(stamps)):
        raise ValueError("Expected increasing camera timestamps")
    zero: int = int(chapter["local_zero_ns"])
    if zero < stamps[0]:
        raise ValueError("Chapter starts before the first exposure")
    source: Path = cam / "checkerboard.jsonl"
    if historical and source.exists():
        raise ValueError("Offline detection cannot replace recorded metadata")
    records: dict[int, Detection] = {} if historical else read_results(source, camera)

    def raw(t: int) -> np.ndarray:
        image: np.ndarray | None = cv2.imread(str(cam / f"{t}.jpg"))
        if image is None or image.shape != (SIZE[1], SIZE[0], 3):
            raise ValueError(f"Missing or invalid SD frame {t}")
        return image

    # Match the original review's sample-and-hold timeline at 15 fps
    ticks: list[int] = [zero + round(i * NS / FPS) for i in range(count)]
    indices: list[int] = [max(0, bisect_right(stamps, t) - 1) for t in ticks]
    used: list[int] = stamps[indices[0] : indices[-1] + 1]
    if historical:
        records = {stamp: offline(raw(stamp)) for stamp in used}
    selected: list[Row] = rows[indices[0] : indices[-1] + 1]
    if chapter.get("compare_edges"):
        chapter = dict(
            chapter,
            original_coverage=edge_coverage(selected, "original_edge_px"),
            revised_coverage=edge_coverage(selected, "edge_px"),
        )
    # The historical log is a separate readout and never triggers artwork
    log_states: list[str] = review_states(
        used,
        [
            {"True": "visible", "False": "hidden"}.get(row.get("visible", ""), "")
            for row in selected
        ],
    )
    states: list[str] = review_states(
        used, [records.get(t, MISSING).state for t in used]
    )
    events: dict[int, str] = transitions(used, states, duration)
    held: list[bool] = [
        (i > 0 and indices[i - 1] == idx) or abs(ticks[i] - stamps[idx]) > HOLD_NS
        for i, idx in enumerate(indices)
    ]
    labels: list[str] = [
        "" if held[i] else events.get(stamps[idx], "") for i, idx in enumerate(indices)
    ]
    levels: list[float] = fades(labels)
    print(
        chapter["source"],
        len(used),
        "exposures",
        len(events),
        "event exposures",
        sum(t not in records for t in used),
        "missing",
        flush=True,
    )
    for i, idx in enumerate(indices):
        stamp: int = stamps[idx]
        offset: int = idx - indices[0]
        result: Detection = records.get(stamp, MISSING)
        event: str = labels[i]
        view: np.ndarray = cv2.remap(raw(stamp), *rect.maps, cv2.INTER_LINEAR)
        panel: np.ndarray = cv2.resize(
            cv2.LUT(view[y : y + h, x : x + w], LUT),
            PANEL,
            interpolation=cv2.INTER_CUBIC,
        )
        if event == "corners" and result.points is not None:
            projected: np.ndarray = rect.project(result.points, crop, PANEL)
            marked: np.ndarray = panel.copy()
            cv2.drawChessboardCorners(
                marked, result.pattern, projected.reshape(-1, 1, 2), True
            )
            panel = cv2.addWeighted(marked, levels[i], panel, 1 - levels[i], 0)
        yield compose(
            panel,
            dict(rows[idx], log_state=log_states[offset]),
            chapter,
            (i + 1) / count,
            states[offset],
            levels[i] if event == "lost" else 0.0,
            historical,
            held[i],
            crop,
        )


def clip_rows(clip: Path) -> tuple[list[Row], list[Row]]:
    """Build a single review directly from the recorder indexes."""
    with (clip / "frames.csv").open() as stream:
        rows: list[Row] = sorted(
            csv.DictReader(stream), key=lambda r: int(r["camera_ns"])
        )
    if not rows:
        raise ValueError("Empty camera clip")
    first: int = int(rows[0]["camera_ns"])
    last: int = int(rows[-1]["camera_ns"])
    for row in rows:
        row.update(run=clip.name, relative_s=str((int(row["camera_ns"]) - first) / NS))
    # A registered tracker uses a different pixel grid after a camera move.
    # Do not draw such coordinates on a merely undistorted image.
    return rows, [
        {
            "source": clip.name,
            "title": "Camera review",
            "local_zero_ns": str(first),
            "end_frame": str((last - first) * FPS // NS + 1),
        }
    ]


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "report", type=Path, help="Contains synchronized.csv and chapters.csv"
    )
    parser.add_argument(
        "cameras", type=Path, nargs="?", help="Camera root for multi-chapter reports"
    )
    parser.add_argument("output", type=Path)
    parser.add_argument("--baseline", type=Path, help="Matched acoustic off.npy")
    parser.add_argument(
        "--seconds", type=float, default=0.5, help="Duration of each annotation"
    )
    parser.add_argument(
        "--offline-detection", action="store_true", help="Historical JPEGs only"
    )
    args: argparse.Namespace = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new video filename")
    if args.cameras is None:
        args.report = args.report.resolve()
        args.cameras = args.report.parent
        rows, chapters = clip_rows(args.report)
    else:
        with (args.report / "synchronized.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        with (args.report / "chapters.csv").open() as stream:
            chapters = list(csv.DictReader(stream))
    cv2.setNumThreads(2)
    command: list[str] = [
        "ffmpeg",
        "-nostdin",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1280x720",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-vf",
        "scale=1920:1080:flags=lanczos",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-preset",
        "veryfast",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(args.output),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        assert encoder.stdin is not None
        start: int = 0
        for chapter in chapters:
            name: str = chapter["source"]
            samples: list[Row] = [r for r in rows if r["run"] == name]
            end: int = int(chapter["end_frame"])
            if end <= start:
                raise ValueError("Chapter ends must increase")
            for image in frames(
                args.cameras / name,
                samples,
                chapter,
                end - start,
                args.seconds,
                args.offline_detection,
            ):
                encoder.stdin.write(image.tobytes())
            start = end
    if encoder.returncode:
        raise RuntimeError("Video encoding failed")
    try:
        attach(
            args.output, args.output, args.report, args.cameras, chapters, args.baseline
        )
    except Exception as exc:
        print(f"Optional acoustic review failed: {exc}", file=sys.stderr)


if __name__ == "__main__":
    main()
