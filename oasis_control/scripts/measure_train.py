################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Closed Station session to JSON. Redirect stdout to a new derived file."""

from __future__ import annotations

import argparse
import hashlib
import json
from bisect import bisect_right
from dataclasses import asdict
from dataclasses import replace
from pathlib import Path
from statistics import median
from typing import Any

from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.control import Inputs
from oasis_control.train.motor01 import Setting
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import Plane
from oasis_control.train.replay import decode
from oasis_control.train.replay import detect_crossings
from oasis_control.train.replay import reconstruct
from oasis_control.train.track import chainage


Row = dict[str, Any]


def trajectory(frames: list[Sample[View]]) -> list[Row]:
    """Adjacent observed secants, mm and seconds. Carry the spatial noise."""
    views: dict[float, View] = {}
    for f in frames:
        if (
            f.done is not None
            and 0 <= f.source <= f.received <= f.done
            and views.setdefault(f.source, f.value) != f.value
        ):
            views[f.source] = View(None, None)
    points: list[Row] = []
    prev: Row = {}
    for t, v in sorted(views.items()):
        if v.rear is None or v.clear is not False:
            prev = {}
            continue
        point: Row = {"time": t, "rear": v.rear}
        if prev and (dt := t - prev["time"]) <= FRAME_GAP:
            point.update(
                velocity=(prev["rear"] - v.rear) / dt,
                v_radius=2 * NOISE_MM / dt,
                mid=t - dt / 2,
            )
            if "mid" in prev:
                span: float = point["mid"] - prev["mid"]
                point.update(
                    acceleration=(point["velocity"] - prev["velocity"]) / span,
                    a_radius=(point["v_radius"] + prev["v_radius"]) / span,
                )
        points.append(point)
        prev = point
    return points


def sound(session: Path, offset: float) -> list[Row]:
    from oasis_perception.acoustics.recording import load
    from oasis_perception.acoustics.spectrum import HOP
    from oasis_perception.acoustics.spectrum import SIZE
    from oasis_perception.acoustics.spectrum import features

    rows: list[Row] = []
    for block in load(session):
        for start in range(0, len(block.samples) - SIZE + 1, HOP):
            row, _ = features(block.samples[start : start + SIZE])
            rows.append(
                dict(
                    row,
                    time=block.stamp(start + SIZE // 2) / 1e9 + offset,
                    first=block.first + start,
                )
            )
    return rows


def align(
    points: list[Row], electrical: list[Row], commands: list[Row], audio: list[Row]
) -> None:
    for channel, limit in ((points, FRAME_GAP), (electrical, 0.25), (commands, 0.25)):
        times: list[float] = [p["time"] for p in channel]
        for block in audio:
            index: int = bisect_right(times, block["time"]) - 1
            if index >= 0 and block["time"] - times[index] < limit:
                block.update({k: v for k, v in channel[index].items() if k != "time"})


def trial(
    frames: list[Sample[View]],
    electrical: list[Row],
    commands: list[Row],
    audio: list[Row],
) -> Row:
    """Correlate on observation time. Never infer rotation from a spectrum."""
    points: list[Row] = trajectory(frames)
    align(points, electrical, commands, audio)
    result: Row = {"trajectory": points, "audio": audio}
    start: float | None = next((r["time"] for r in commands if r.get("pwm")), None)
    if start is None:
        return result
    end: float | None = next(
        (r["time"] for r in commands if r["time"] > start and r.get("pwm") == 0), None
    )
    before: list[float] = [p["rear"] for p in points if 0 <= start - p["time"] <= 0.5]
    result.update(
        trigger=start,
        zero_command=end,
        rail_onset=next(
            (
                r["time"]
                for r in electrical
                if start <= r["time"] < (end or float("inf"))
                and (r.get("volts") or 0) > 0.05
            ),
            None,
        ),
    )
    background: list[float] = [
        b["pwm1_dbfs"] for b in audio if 0.064 <= start - b["time"] <= 0.5
    ]
    if len(background) >= 3:
        result["excitation_window"] = next(
            (
                [b["time"] - 0.064, b["time"] + 0.064]
                for b in audio
                if start <= b["time"] < (end or float("inf"))
                and b["pwm1_dbfs"] > max(background) + 6
            ),
            None,
        )
    if len(before) >= 3 and max(before) - min(before) <= 2 * NOISE_MM:
        origin: float = median(before)
        for p in points:
            p["displacement"] = origin - p["rear"]
        result["first_resolved_motion"] = next(
            (
                p["time"]
                for p in points
                if start <= p["time"] <= (end or float("inf"))
                and p["displacement"] > 2 * NOISE_MM
            ),
            None,
        )
        # Only use contiguous forward launch observations. A later return
        # or a second start cannot supply the missing displacement
        markers: dict[int, Row] = {}
        previous: Row | None = None
        for point in points:
            if point["time"] < start:
                previous = point
                continue
            if (
                previous is None
                or "velocity" not in point
                or (end and point["time"] > end)
            ):
                break
            for mm in (10, 20, 50, 100):
                if (
                    previous["displacement"] < mm <= point["displacement"]
                    and mm not in markers
                ):
                    markers[mm] = {
                        "seconds": [previous["time"] - start, point["time"] - start],
                        "velocity": point["velocity"],
                        "acceleration": point.get("acceleration"),
                        "a_radius": point.get("a_radius"),
                        "v_radius": point["v_radius"],
                    }
            previous = point
        result["launch_mm"] = markers
        continuous: bool = all("velocity" in p for p in points if p["time"] >= start)
        if (
            end
            and continuous
            and points
            and points[-1]["time"] - end >= 0.5
            and not any(r["time"] > end and r.get("pwm") for r in commands)
        ):
            after: list[float] = [
                p["rear"]
                for p in points
                if 0 <= points[-1]["time"] - p["time"] <= 0.5 and p["time"] > end
            ]
            brake: Row | None = next(
                (p for p in reversed(points) if 0 <= end - p["time"] <= FRAME_GAP), None
            )
            if len(after) >= 3 and max(after) - min(after) <= 2 * NOISE_MM:
                result.update(
                    displacement=origin - median(after), spatial_radius=2 * NOISE_MM
                )
                if brake:
                    result.update(
                        coast_from_last_exposure=brake["rear"] - median(after),
                        brake_exposure_age=end - brake["time"],
                    )
    return result


def analyze(rows: list[Row], native: Path | None) -> Row:
    head: Row = next(r for r in rows if "start" in r)
    log: list[Row] = sorted((r for r in rows if "inputs" in r), key=lambda r: r["seq"])
    records: list[tuple[Inputs, int]] = []
    commands: list[Row] = []
    frames: list[Sample[View]] = []
    rail: dict[float, float] = {}
    feed: dict[float, Row] = {}
    offsets: list[float] = []
    gaps: bool = any(r.get("trace_incomplete") for r in rows)
    releases: list[float] = [r["stop"] for r in rows if "stop" in r]
    for n, r in enumerate(log):
        i: Inputs = decode(r)
        if n and r["seq"] != log[n - 1]["seq"] + 1:
            gaps = True
        if gaps and n and r["seq"] != log[n - 1]["seq"] + 1:
            records.append((Inputs((records[-1][0].now + i.now) / 2), 0))
        sent: float = r.get("sent_at") or r.get("dispatched", i.now)
        records.append((replace(i, now=sent), r.get("pwm", 0)))
        frames.extend(i.views + i.history + ((i.view,) if i.view else ()))
        for scan in i.rails:
            rail[scan.source] = scan.value.volts
        for pair in i.feeds:
            feed[pair.source] = asdict(pair.value)
        if i.rail:
            rail[i.rail.source] = i.rail.value.volts
        if i.feed:
            feed[i.feed.source] = asdict(i.feed.value)
        commands.append(
            {
                "time": sent,
                "requested": r.get("requested"),
                "proposed": r.get("proposed"),
                "duty": r.get("duty"),
                "pwm": r.get("pwm"),
                "applied": r.get("pins"),
                "decision": i.now,
            }
        )
        offsets.append(r.get("clock", r.get("dispatched", i.now)) - r["wall_ns"] / 1e9)
    records.extend((Inputs(t), 0) for t in releases)
    electrical: list[Row] = []
    feeds: list[float] = sorted(feed)
    for t, v in sorted(rail.items()):
        j: int = bisect_right(feeds, t) - 1
        electrical.append(
            {
                "time": t,
                "volts": v,
                "feed": feed[feeds[j]] if j >= 0 and t - feeds[j] < 0.25 else None,
                "feed_time": feeds[j] if j >= 0 else None,
            }
        )
    error: float = max(abs(o - head["offset"]) for o in offsets)
    audio: list[Row] = []
    if native and native.name != str(head["session"]):
        raise ValueError("native folder does not match Station session")
    if native and error < 0.01:
        audio = sound(native, head["offset"])
    result: Row = {
        "session": head,
        "trace_gaps": gaps,
        "max_clock_residual": error,
        "commands": commands,
        "electrical": electrical,
        "crossings": detect_crossings(frames, STATION_PLANE),
    }
    if native:
        result["audio_source"] = str(native)
        result["audio_index_sha256"] = hashlib.sha256(
            (native / "microphone/audio.jsonl").read_bytes()
        ).hexdigest()
    if head["operation"] == "lap":
        origin: float | None = next(
            (r["origin"] for r in log if r.get("origin") is not None), None
        )
        start: float | None = next((c["time"] for c in commands if c["pwm"]), None)
        if origin is not None and start is not None:
            result["origin_mm"] = origin
            # Original clips used a departure-relative plane
            plane = next(
                (r["return_plane"] for r in log if r.get("return_plane") is not None),
                origin,
            )
            result["return_plane_mm"] = plane
            result["return_brackets"] = detect_crossings(
                frames, Plane(plane, 105, 120), (start,), spatial=True
            )
    if head["operation"] in ("study", "pair"):
        profile = head["profile"]
        study = Study(
            tuple(
                Setting(*s)
                for s in profile["ladder"]
                if head["operation"] == "study" or s[0] == 59
            )
        )
        laps = reconstruct(records, study, profile["max_amps"], STATION_PLANE)
        result["candidate_laps" if gaps else "laps"] = [asdict(lap) for lap in laps]
    # Report actual dispatched intervals, including every retry and slow
    # approach. A lost tail cannot establish the final duration
    segments: list[Row] = []
    for row, command in zip(log, commands):
        key: tuple[str | None, int | None] = (row.get("phase"), command["pwm"])
        if not segments or key != (segments[-1]["phase"], segments[-1]["pwm"]):
            if segments:
                segments[-1]["seconds"] = command["time"] - segments[-1]["time"]
            segments.append(
                {
                    "time": command["time"],
                    "phase": key[0],
                    "pwm": key[1],
                    "seconds": None,
                }
            )
    result["segments"] = segments
    result["pairs"] = [dict(source=t, **feed[t]) for t in feeds]
    result.update(trial(frames, electrical, commands, audio))
    # Without a surveyed offset, keep the local camera coordinates
    equipment = (head.get("profile") or {}).get("protection", {})
    center = equipment.get("print_center_mm")
    if isinstance(center, (float, int)) and not isinstance(center, bool):
        for point in result["trajectory"]:
            point["chainage_mm"] = chainage(center, point["rear"])
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=int)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--native", type=Path)
    args = parser.parse_args()
    rows: list[Row] = []
    sources: dict[str, str] = {}
    for path in args.traces:
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for line in stream:
                digest.update(line)
                row = json.loads(line)
                if row.get("session") == args.session:
                    rows.append(row)
        sources[str(path)] = digest.hexdigest()
    result = analyze(rows, args.native)
    print(json.dumps(dict(result, sources=sources), allow_nan=False))


if __name__ == "__main__":
    main()
