################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline tone and broadband observations. No rotational speed inference."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.recording import Segment
from oasis_perception.acoustics.telemetry import Environment
from oasis_perception.acoustics.telemetry import Row
from oasis_perception.acoustics.telemetry import Telemetry


# 128 ms spans exactly 125 cycles of the nominal 976.5625 Hz PWM at 48 kHz
SIZE: int = 6144
HOP: int = SIZE // 4
PWM: float = 976.5625
FREQ: np.ndarray = np.fft.rfftfreq(SIZE, 1 / RATE)
WINDOW: np.ndarray = np.hanning(SIZE)
# Exclude rumble below 40 Hz and two Hann main-lobe bins either side of PWM
OTHER: np.ndarray = (FREQ >= 40) & (
    np.abs(FREQ - np.rint(FREQ / PWM) * PWM) > 2 * RATE / SIZE
)
# Analysis thresholds only. Neither class establishes mechanical rest
IDLE_V: float = 0.1
MOTION_MM_S: float = 10.0


def db(value: np.ndarray) -> np.ndarray:
    # Amplitude dB relative to digital full scale, floor at -140 dB
    return 20 * np.log10(np.maximum(value, 1e-7))


def features(samples: np.ndarray) -> tuple[Row, np.ndarray]:
    raw: np.ndarray = samples.astype(float) / 32768
    centered: np.ndarray = raw - raw.mean()
    # Coherent gain correction for a bin-centered sinusoid, single sided
    amplitude: np.ndarray = 2 * np.abs(np.fft.rfft(centered * WINDOW)) / WINDOW.sum()
    amplitude[[0, -1]] *= 0.5
    spectrum: np.ndarray = db(amplitude)
    peak: int = int(np.argmax(np.where(FREQ >= 40, amplitude, 0)))
    other: int = int(np.argmax(np.where(OTHER, amplitude, 0)))
    # Parseval power of the 4–16 kHz band relative to full-scale squared
    high: np.ndarray = amplitude[(FREQ >= 4000) & (FREQ < 16000)]
    band: float = float(
        np.linalg.norm(high) * WINDOW.sum() / np.sqrt(2 * SIZE * (WINDOW**2).sum())
    )
    row: Row = {
        "rms_dbfs": float(db(np.sqrt(np.mean(raw**2)))),
        "clipped": int(np.count_nonzero((samples == -32768) | (samples == 32767))),
        "dominant_hz": float(FREQ[peak]) if amplitude[peak] else None,
        "peak_dbfs": float(spectrum[peak]),
        "other_hz": float(FREQ[other]) if amplitude[other] else None,
        "other_dbfs": float(spectrum[other]),
        "high_dbfs": float(db(np.asarray(band))),
    }
    for n in range(1, 7):
        k: int = round(n * PWM * SIZE / RATE)
        row[f"pwm{n}_dbfs"] = float(spectrum[k - 1 : k + 2].max())
    return row, spectrum


def state(row: Row) -> str:
    volts: float | None = row["volts"]
    speed: float | None = row["speed_mm_s"]
    if volts is None:
        return "unknown"
    if abs(volts) < IDLE_V:
        if row["duty"] == 0:
            if speed is not None and speed >= MOTION_MM_S:
                return "coasting"
            return "off"
        return "low voltage"
    if speed is None:
        return "powered untracked"
    return "moving" if speed >= MOTION_MM_S else "powered low speed"


def describe(
    rows: list[Row], spectra: np.ndarray, output: Path, reference: Path | None
) -> None:
    labels: np.ndarray = np.array([r["state"] for r in rows])
    levels: dict[str, np.ndarray] = {
        label: np.median(spectra[labels == label], axis=0)
        for label in sorted(set(labels))
    }
    background: np.ndarray | None = levels.get("off")
    if reference:
        background = np.load(reference, allow_pickle=False)
        if background.shape != FREQ.shape:
            raise ValueError("Incompatible noise spectrum")
    if "off" in levels:
        np.save(output / "off.npy", levels["off"])
    if background is not None:
        levels["background"] = background
        for row, spectrum in zip(rows, spectra):
            row["pwm1_above_background_db"] = row["pwm1_dbfs"] - float(
                background[124:127].max()
            )
            excess: np.ndarray = np.where(OTHER, spectrum - background, -np.inf)
            row["excess_hz"] = float(FREQ[excess.argmax()])
            row["excess_db"] = float(excess.max())
    np.savetxt(
        output / "fingerprint.csv",
        np.column_stack([FREQ, *levels.values()]),
        delimiter=",",
        header="hz," + ",".join(levels),
        comments="",
        fmt="%.4f",
    )
    with (output / "correlations.csv").open("w", newline="") as stream:
        writer: Any = csv.writer(stream)
        writer.writerow(["state", "measurement", "feature", "pairs", "pearson_r"])
        for group in ["all", *sorted(set(labels))]:
            for key in ("volts", "station_ma", "far_ma", "speed_mm_s"):
                for feature in (
                    "rms_dbfs",
                    "dominant_hz",
                    "other_hz",
                    "high_dbfs",
                    "pwm1_dbfs",
                    "pwm2_dbfs",
                ):
                    pairs: np.ndarray = np.array(
                        [
                            (abs(r[key]), r[feature])
                            for r in rows
                            if r[key] is not None
                            and r[feature] is not None
                            and group in ("all", r["state"])
                        ]
                    )
                    if len(pairs) >= 3 and all(np.ptp(pairs, axis=0) > 0):
                        writer.writerow(
                            [
                                group,
                                key + "_q16" if key.endswith("_ma") else key,
                                feature,
                                len(pairs),
                                np.corrcoef(pairs.T)[0, 1],
                            ]
                        )


def analyze(
    session: Path,
    segments: list[Segment],
    output: Path,
    reference: Path | None = None,
    samples: Path | None = None,
) -> tuple[list[Row], np.ndarray]:
    telemetry: Telemetry = Telemetry(samples or session / "samples.jsonl")
    path: Path = session / "manifest.yaml"
    manifest: Row = json.loads(path.read_text()) if path.exists() else {}
    motors: list[str] = manifest.get("metadata", {}).get("motor_ids") or []
    air: Environment = Environment(session)
    rows: list[Row] = []
    spectra: list[np.ndarray] = []
    for segment in segments:
        previous: Row = {}
        for i in range(0, len(segment.samples) - SIZE + 1, HOP):
            stamp: int = segment.stamp(i + SIZE // 2)
            row, spectrum = features(segment.samples[i : i + SIZE])
            row.update(telemetry.at(stamp))
            row.update(air.at(stamp))
            row.update(
                stamp_ns=stamp,
                first_frame=segment.first + i,
                motors="+".join(motors),
                state=state(row),
            )
            # Flag a simultaneous current dropout for review, never infer cause
            row["drop_candidate"] = bool(
                row["duty"]
                and previous.get("duty") == row["duty"]
                and all(
                    previous.get(k) is not None
                    and row[k] is not None
                    and abs(previous[k]) > 0
                    and abs(row[k]) < 0.5 * abs(previous[k])
                    for k in ("station_ma", "far_ma")
                )
            )
            previous = row
            rows.append(row)
            spectra.append(spectrum)
    if not rows:
        raise ValueError("Less than one contiguous FFT window")
    output.mkdir(parents=True, exist_ok=True)
    matrix: np.ndarray = np.array(spectra)
    describe(rows, matrix, output, reference)
    np.savez_compressed(
        output / "spectra.npz",
        hz=FREQ,
        stamp_ns=np.array([r["stamp_ns"] for r in rows]),
        dbfs=matrix.astype(np.float32),
    )
    with (output / "features.csv").open("w", newline="") as file:
        writer: csv.DictWriter[str] = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with (output / "controller.csv").open("w", newline="") as stream:
        events: Any = csv.writer(stream)
        events.writerow(["stamp_ns", "native_frame", "button"])
        for t, name in telemetry.buttons:
            for s in segments:
                if s.stamp(0) <= t < s.stamp(len(s.samples)):
                    frame: int = round(
                        float(
                            np.interp(
                                t - s.origin, s.frames * NS / RATE + s.offsets, s.frames
                            )
                        )
                    )
                    events.writerow([t, s.first + frame, name])
    return rows, matrix
