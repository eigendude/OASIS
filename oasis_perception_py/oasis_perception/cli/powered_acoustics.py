################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Render a shadow report from a closed experiment and calibrated idle recording."""

from __future__ import annotations

import argparse
import html
import json
import subprocess
from bisect import bisect_left
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.kinematics import Motion
from oasis_perception.acoustics.kinematics import context
from oasis_perception.acoustics.qualification import assessment
from oasis_perception.acoustics.qualification import overhead
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.recording import load
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.report import points
from oasis_perception.acoustics.report import report
from oasis_perception.acoustics.report import summary
from oasis_perception.acoustics.shadow import relationships
from oasis_perception.acoustics.shadow import spectral_evidence
from oasis_perception.acoustics.shadow import write_rows
from oasis_perception.acoustics.spectrum import analyze
from oasis_perception.acoustics.telemetry import Row
from oasis_perception.acoustics.telemetry import Telemetry


def playback(pcm: np.ndarray) -> tuple[np.ndarray, float]:
    # One gain across the entire listening copy, at most +30 dB with 3 dB headroom
    peak: float = float(np.max(np.abs(pcm.astype(float))))
    gain: float = min(30.0, -3.0 - 20 * float(np.log10(peak / 32768))) if peak else 0.0
    return np.rint(pcm.astype(float) * 10 ** (gain / 20)).astype("<i2"), gain


def movie(
    camera: Path, rows: list[Row], zero: int, track: Path, seconds: float, output: Path
) -> Path:
    from oasis_perception.cli.experiment_video import FPS
    from oasis_perception.cli.experiment_video import frames

    times: list[int] = [r["stamp_ns"] for r in rows]
    exposures: list[dict[str, str]] = []
    reference: dict[str, float] = {}
    for stamp in sorted(int(p.stem) for p in camera.glob("*.jpg") if p.stem.isdigit()):
        if not zero <= stamp < zero + seconds * NS:
            continue
        i: int = bisect_left(times, stamp)
        nearest: int = min(
            (max(0, i - 1), min(i, len(times) - 1)), key=lambda j: abs(times[j] - stamp)
        )
        row: Row = rows[nearest] if abs(times[nearest] - stamp) < NS // 10 else {}
        edge: str = row.get("landmark", "")
        shift: float | None = None
        if row.get("x_mm") is not None:
            shift = row["x_mm"] - reference.setdefault(edge, row["x_mm"])
        values: Row = {
            "camera_ns": stamp,
            "relative_s": (stamp - zero) / NS,
            "measured_v": row.get("volts"),
            "requested_v": row.get("request_v"),
            "station_mA": row.get("station_ma"),
            "far_mA": row.get("far_ma"),
            "state": row.get("phase", ""),
            "duty": row.get("duty"),
            "shift_right_mm": shift,
        }
        exposures.append(
            {k: str(v) if v is not None else "" for k, v in values.items()}
        )
    if not exposures:
        raise ValueError("No Station camera exposures overlap this recording")
    motor: str = rows[0]["motors"]
    chapter: dict[str, str] = {
        "source": camera.name,
        "title": f"Motor {motor}",
        "phase": "ACOUSTICS  /  SHADOW",
        "note": "Station microphone    •    playback gain only",
        "local_zero_ns": str(zero),
    }
    write_rows(output / "exposures.csv", list(exposures))
    video: Path = output / "station.mp4"
    count: int = round(seconds * FPS)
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
        "-i",
        str(track),
        "-vf",
        "scale=1920:1080:flags=lanczos",
        "-c:v",
        "libx264",
        "-threads",
        "3",
        "-preset",
        "veryfast",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-c:a",
        "aac",
        "-b:a",
        "128k",
        "-movflags",
        "+faststart",
        str(video),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        assert proc.stdin is not None
        for image in frames(camera, exposures, chapter, count, 0.5, False):
            proc.stdin.write(image.tobytes())
    if proc.returncode:
        raise RuntimeError("Video encoding failed")
    return video


def review(session: Path, reference: Path, output: Path, camera: Path | None) -> None:
    meta: Row = json.loads((session / "microphone/audio.json").read_text())
    if meta["gain_step"] != 8 or meta["usb_id"] != "046d:0a03":
        raise ValueError("Recorder does not match idle reference")
    telemetry: Telemetry = Telemetry(session / "samples.jsonl")
    segments = load(session)
    zero: int = segments[0].stamp(0)
    seconds: float = (segments[-1].stamp(len(segments[-1].samples)) - zero) / NS
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    rows, spectra = analyze(session, segments, output, reference / "off.npy")
    motion: Motion = Motion(session, telemetry)
    context(rows, motion)
    for row in rows:
        _, status = telemetry.nearest("traction_status", row["stamp_ns"])
        row["request_v"] = status.get("requested_voltage")
    with np.load(reference / "spectra.npz", allow_pickle=False) as idle:
        tracks = spectral_evidence(rows, spectra, idle["dbfs"], output)
    fits: list[Row] = relationships(rows, tracks)
    write_rows(output / "velocity.csv", fits)
    write_rows(output / "shadow.csv", rows)
    pcm: np.ndarray = np.zeros(round(seconds * RATE), dtype="<i2")
    for segment in segments:
        segment.mix(pcm, zero)
    listening, gain = playback(pcm)
    track: Path = output / "listening.flac"
    listening_copy(track, listening)
    cost: Row = overhead(meta)
    cost["playback_gain_db"] = gain
    (output / "overhead.json").write_text(json.dumps(cost, indent=2))
    details: str = summary(session, rows, spectra)
    details += f'<p>Motor {html.escape(rows[0]["motors"])} · Listening gain {gain:+.1f} dB · CPU {cost["cpu_percent_one_core"]:.1f}% of one core · Full publication {cost["publication_complete"]}</p>'
    findings: str = assessment(rows, fits, output, zero, motion.reason, spectra)
    data: list[list[object]] = points(rows, spectra, zero, 0, seconds, session.name)
    report(
        output / "index.html", track, seconds, data, details=details, findings=findings
    )
    if camera:
        video: Path = movie(camera, rows, zero, track, seconds, output)
        report(
            output / "index.html",
            video,
            seconds,
            data,
            details=details,
            findings=findings,
        )


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--camera", type=Path)
    args: argparse.Namespace = parser.parse_args()
    review(args.session, args.reference, args.output, args.camera)


if __name__ == "__main__":
    main()
