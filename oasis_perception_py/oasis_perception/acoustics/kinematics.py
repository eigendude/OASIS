################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline motion and electrical context for shadow acoustic observations."""

from __future__ import annotations

import json
from bisect import bisect_right
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.telemetry import FRESH
from oasis_perception.acoustics.telemetry import Row
from oasis_perception.acoustics.telemetry import Telemetry


# Two 15 Hz exposures on either side, with a small allowance for jitter
RADIUS: int = 150_000_000
# Match the departure study's minimum resolved motion in mm
TRAVEL: float = 3.0
# Review bins only, in mm/s and mm/s²
MOVING: float = 10.0
ACCEL: float = 30.0
# Keep a quarter second of stable evidence for load and rolling labels
DWELL: int = NS // 4


class Motion:
    def __init__(self, session: Path, telemetry: Telemetry) -> None:
        self.camera: dict[int, Row] = telemetry.data["camera"]
        self.times: list[int] = telemetry.times.get("camera", [])
        self.phases: list[tuple[int, str]] = []
        self.stop: int | None = None
        self.reason: str = ""
        path: Path = session / "experiment.jsonl"
        if path.is_file():
            with path.open() as stream:
                for line in stream:
                    event: Row = json.loads(line)
                    if (
                        event["event"] == "sequence"
                        and event.get("camera_ns")
                        and event["phase"] != "feeder_shift"
                    ):
                        self.phases.append((event["camera_ns"], event["phase"]))
                    if event["event"] == "stop":
                        self.stop = event["received_ns"]
                        self.reason = event["reason"]

    def phase(self, t: int) -> str:
        return next(
            (name for start, name in reversed(self.phases) if start <= t), "initial"
        )

    def measure(self, t: int) -> Row:
        phase: str = self.phase(t)
        front: bool = phase in ("approach", "occlusion")
        key: str = "front_mm" if front else "mm"
        row: Row = {
            "landmark": key,
            "sequence": phase,
            "x_mm": None,
            "velocity_mm_s": None,
        }
        if phase in ("off_camera", "handoff", "rolling_exit"):
            return row
        stamps: list[int] = self.times[
            bisect_right(self.times, t - RADIUS) : bisect_right(self.times, t + RADIUS)
        ]
        if (
            len(stamps) < 3
            or not stamps[0] <= t <= stamps[-1]
            or max(np.diff(stamps)) > FRESH
        ):
            return row
        if any(self.phase(stamp) != phase for stamp in stamps):
            return row
        positions: np.ndarray = np.asarray(
            [self.camera[stamp].get(key) for stamp in stamps], dtype=float
        )
        if not np.all(np.isfinite(positions)):
            return row
        # Center the regression in integer ns before converting to seconds
        times: np.ndarray = (np.array(stamps) - t) / NS
        slope, intercept = np.polyfit(times, positions, 1)
        if np.max(np.abs(positions - (intercept + times * slope))) > TRAVEL:
            return row
        row.update(x_mm=float(intercept), velocity_mm_s=float(slope))
        return row


def context(rows: list[Row], motion: Motion) -> None:
    """Label observations independently of acoustic values or a control decision."""
    # Use distinct paired off-state scans because RMS offsets differ by feeder
    idle: dict[int, tuple[float, float]] = {}
    for r in rows:
        if (
            r["state"] == "off"
            and r["station_ns"] == r["far_ns"]
            and r["station_ma"] is not None
            and r["far_ma"] is not None
        ):
            idle[r["station_ns"]] = (r["station_ma"], r["far_ma"])
    reference: np.ndarray = np.asarray(list(idle.values()))
    center: np.ndarray = (
        np.median(reference, axis=0) if len(idle) >= 5 else np.array([np.nan, np.nan])
    )
    # Three robust standard deviations with a 10 mA floor for quiet meters
    scale: np.ndarray = (
        np.maximum(10, 3 * 1.4826 * np.median(np.abs(reference - center), axis=0))
        if len(idle) >= 5
        else center
    )
    history: list[Row] = []
    powered: bool = False
    moved: bool = False
    initial: float | None = None
    for row in rows:
        t: int = row["stamp_ns"]
        row.update(motion.measure(t))
        v: float | None = row["velocity_mm_s"]
        row["speed_mm_s"] = abs(v) if v is not None else None
        pair: tuple[float, float] = (row["station_ma"], row["far_ma"])
        load: str = "unknown"
        if len(idle) >= 5 and None not in pair and row["station_ns"] == row["far_ns"]:
            load = (
                "idle-like"
                if np.all(np.abs(np.asarray(pair) - center) <= scale)
                else "changed"
            )
        drive: bool = row["duty"] is not None and abs(row["duty"]) > 0
        stop: bool = motion.stop is not None and t >= motion.stop
        if history and (
            t - history[-1]["stamp_ns"] > FRESH
            or row["landmark"] != history[-1]["landmark"]
            or row["sequence"] != history[-1]["sequence"]
        ):
            if (
                row["landmark"] != history[-1]["landmark"]
                or t - history[-1]["stamp_ns"] > FRESH
            ):
                initial = None
            history.clear()
        while history and t - history[0]["stamp_ns"] > DWELL + FRESH:
            history.pop(0)
        stable: bool = bool(history and t - history[0]["stamp_ns"] >= DWELL)
        row.update(
            load=load, energized=drive, acceleration_mm_s2=None, contact_candidate=False
        )
        label: str = "unknown"
        if not drive:
            if powered and row["duty"] == 0 and v is not None and abs(v) >= MOVING:
                label = "stopping"
            elif row["state"] == "off":
                label = "traction off"
            initial = row["x_mm"]
            moved = False
        else:
            powered = True
            if initial is None:
                initial = row["x_mm"]
            if stable and all(r["energized"] for r in history):
                row["contact_candidate"] = bool(
                    load == "idle-like"
                    and any(r["load"] == "changed" for r in history)
                    and abs(row["volts"] or 0) > 0.5
                )
            if v is None:
                label = "powered, motion unknown"
            elif abs(v) < MOVING:
                label = "PWM before motion" if not moved else "powered low speed"
                if load == "idle-like" and abs(row["volts"] or 0) > 0.5:
                    label = "powered low speed with idle-like current"
                if (
                    stable
                    and load == "changed"
                    and all(
                        r["load"] == "changed"
                        and r["energized"]
                        and r["speed_mm_s"] is not None
                        and r["speed_mm_s"] < MOVING
                        for r in history
                    )
                ):
                    label = "loaded stationary candidate"
            elif (
                not moved
                and initial is not None
                and abs(row["x_mm"] - initial) >= TRAVEL
                and row["sequence"] in ("initial", "forward", "reverse")
            ):
                label = "breakaway"
                moved = True
            else:
                label = "moving"
                if stable and all(
                    r["speed_mm_s"] is not None and r["energized"] for r in history
                ):
                    accel: float = (
                        (abs(v) - history[0]["speed_mm_s"])
                        * NS
                        / (t - history[0]["stamp_ns"])
                    )
                    row["acceleration_mm_s2"] = accel
                    if accel > ACCEL:
                        label = "acceleration"
                    elif abs(accel) <= ACCEL and all(
                        r["speed_mm_s"] >= MOVING for r in history
                    ):
                        label = "steady rolling"
                    elif accel < -ACCEL:
                        label = "deceleration"
        if stop and motion.stop is not None and (drive or t - motion.stop < DWELL):
            label = "stopping"
        row.update(
            phase=label,
            pass_by=row["sequence"]
            in ("approach", "occlusion", "handoff", "moving_return")
            and not stop,
        )
        history.append(row)
