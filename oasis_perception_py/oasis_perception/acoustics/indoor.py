################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Match room observations and camera passages independently of spectral levels."""

from __future__ import annotations

import csv
import json
from bisect import bisect_right
from collections import defaultdict
from pathlib import Path

import numpy as np
from oasis_perception.acoustics.air import UNKNOWN
from oasis_perception.acoustics.air import observed
from oasis_perception.acoustics.conditions import comparable
from oasis_perception.acoustics.conditions import match_key
from oasis_perception.acoustics.conditions import route
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.report import listening_duration
from oasis_perception.acoustics.report import listening_path
from oasis_perception.acoustics.spectrum import SIZE
from oasis_perception.acoustics.spectrum import WINDOW
from oasis_perception.acoustics.telemetry import Row


# Six disjoint Hann windows sampled every four hops, covering 768 ms
STRIDE: int = 4
COUNT: int = 6
SPAN: int = STRIDE * COUNT
# A sustained rise requires four windows above the idle p95 plus 6 dB
MARGIN: float = 6.0
# Convert squared coherent amplitudes into single-sided integrated power
POWER: float = float(WINDOW.sum() ** 2 / (2 * SIZE * (WINDOW**2).sum()))


def whine(matrix: np.ndarray) -> np.ndarray:
    return 10 * np.log10(
        POWER * np.sum(10 ** (matrix[:, 124:127].astype(float) / 10), axis=1)
    )


def sustained(levels: np.ndarray, threshold: float) -> bool:
    return len(levels) == COUNT and int(np.sum(levels >= threshold)) >= 4


class Context:
    def __init__(self, source: Path, labels: list[Row] | None = None) -> None:
        self.labels: list[Row] = labels or []
        self.groups: dict[str, list[Row]] = defaultdict(list)
        if source.is_file():
            for line in source.read_text().splitlines():
                data: Row = json.loads(line)
                kind: str = data["kind"]
                if kind == "receipt":
                    continue
                label: str = kind if kind != "fans" else "fans/" + data["host"]
                self.groups[label].append(data)
        self.times: dict[str, list[int]] = {}
        for label, items in self.groups.items():
            items.sort(key=lambda r: r["stamp_ns"])
            self.times[label] = [r["stamp_ns"] for r in items]

    def at(self, stamp: int) -> Row:
        data: Row = {
            "spotify": None,
            "output": None,
            "spotify_desktop": None,
            "fans": {},
        }
        for label, times in self.times.items():
            i: int = bisect_right(times, stamp) - 1
            ttl: float = 5 if label == "spotify" else 2
            if i < 0 or stamp - times[i] > ttl * NS:
                continue
            sample: Row = self.groups[label][i]
            if label.startswith("fans/"):
                data["fans"][sample["host"]] = sample["rpm"]
            elif label in data:
                data[label] = sample
        data["route"] = route(data)
        return data


def number(row: Row, name: str) -> float | None:
    return float(row[name]) if row.get(name) not in (None, "") else None


def median(rows: list[Row], key: str) -> float | None:
    values: list[float] = [v for r in rows if (v := number(r, key)) is not None]
    return round(float(np.median(values)), 2) if values else None


def equivalent(a: Row, b: Row) -> bool:
    return bool(
        a["motor"]
        and b["motor"]
        and a["motor"] != b["motor"]
        and a["landmark"] == b["landmark"]
        and a["velocity"] is not None
        and b["velocity"] is not None
        and a["x"] is not None
        and b["x"] is not None
        and abs(a["x"] - b["x"]) <= 10
        and abs(a["velocity"] - b["velocity"])
        <= 0.1 * min(abs(a["velocity"]), abs(b["velocity"]))
    )


def features(path: Path) -> list[Row]:
    with path.open() as stream:
        return list(csv.DictReader(stream))


class Trial:
    def __init__(
        self, folder: Path, rows: list[Row], context: Context, threshold: float
    ) -> None:
        self.rows: list[Row] = rows
        self.context: Context = context
        self.threshold: float = threshold
        with np.load(folder / "spectra.npz", allow_pickle=False) as f:
            self.spectra: np.ndarray = f["dbfs"]
        self.whine: np.ndarray = whine(self.spectra)
        self.stamps: list[int] = [int(r["stamp_ns"]) for r in rows]
        self.zero: int = self.stamps[0] - round(SIZE / 2 * NS / RATE)
        self.t: list[float] = [round((s - self.zero) / NS, 5) for s in self.stamps]

    def indices(self, i: int) -> list[int]:
        ix: list[int] = list(range(i, i + SPAN, STRIDE))
        if i < 0 or ix[-1] >= len(self.t) or self.t[ix[-1]] - self.t[i] > 0.66:
            return []
        if any(int(self.rows[j]["clipped"]) for j in ix):
            return []
        return ix

    def parked(self, start: int = 0) -> list[int]:
        controls: list[int] = []
        i: int = start
        while i + SPAN <= len(self.rows):
            group: list[Row] = self.rows[i : i + SPAN]
            if self.indices(i) and all(
                r["state"] == "off"
                and (
                    "phase" not in r
                    or (
                        r["phase"] == "traction off"
                        and number(r, "request_v") == 0
                        and r["load"] == "idle-like"
                        and number(r, "speed_mm_s") is not None
                        and float(r["speed_mm_s"]) < 10
                    )
                )
                for r in group
            ):
                controls.append(i)
                i += SPAN
            else:
                i += 1
        return controls

    def conditions(self, i: int) -> Row:
        start: int = self.stamps[i] - 64_000_000
        end: int = self.stamps[i + SPAN - STRIDE] + 64_000_000
        ctx: Row = self.context.at((start + end) // 2)
        # Include every change inside the window, even a brief route switch
        times: set[int] = {start, end - 1}
        for stamps in self.context.times.values():
            times.update(
                stamps[bisect_right(stamps, start) : bisect_right(stamps, end - 1)]
            )
        return {
            "context": ctx,
            "observed": observed(self.context.labels, start, end),
            "stable": all((comparable(ctx, self.context.at(t)) for t in times)),
        }

    def clip(self, i: int) -> Row:
        ix: list[int] = self.indices(i)
        selected: list[Row] = [self.rows[j] for j in ix]
        spectrum: np.ndarray = np.median(self.spectra[ix], axis=0)
        return {
            "t": round(self.t[i] - 0.064, 4),
            "rms": median(selected, "rms_dbfs"),
            "whine": round(float(np.median(self.whine[ix])), 2),
            "hit": sustained(self.whine[ix], self.threshold),
            "levels": np.round(spectrum[:769].astype(float), 1).tolist(),
            "v": median(selected, "volts"),
            "station": median(selected, "station_ma"),
            "far": median(selected, "far_ma"),
            "speed": median(selected, "speed_mm_s"),
            "velocity": median(selected, "velocity_mm_s"),
            "x": median(selected, "x_mm"),
            "landmark": selected[0].get("landmark"),
            "motor": selected[0]["motors"],
            **self.conditions(i),
        }

    def comparison(self, i: int, controls: list[int]) -> Row:
        event: Row = self.clip(i)
        at: Row = event["context"]
        if not controls:
            event.update(background=None, masked=None)
            return event

        def suitable(other: Row) -> bool:
            return bool(
                event["stable"]
                and other["stable"]
                and comparable(at, other["context"])
                and event["observed"] != UNKNOWN
                and event["observed"] == other["observed"]
            )

        # Require a reference within three minutes. Retain exploratory
        # playback if the room state could not be established.
        near: list[int] = [n for n in controls if abs(self.t[n] - self.t[i]) <= 180]
        if not near:
            event.update(background=None, matched=False, masked=None)
            return event

        def rank(n: int) -> tuple:
            other: Row = self.conditions(n)
            return (
                not suitable(other),
                match_key(at) != match_key(other["context"]),
                abs(i - n),
            )

        j: int = min(near, key=rank)
        background: Row = self.clip(j)
        music: Row = at.get("spotify") or {}
        matched: bool = suitable(background)
        event.update(background=background, matched=matched, masked=None)
        if matched and music.get("state") == "playing":
            event["masked"] = (
                not event["hit"] and event["whine"] - background["whine"] < MARGIN
            )
        return event

    def timeline(self) -> list[list]:
        result: list[list] = []
        for j, r in enumerate(self.rows):
            pair: bool = bool(r["station_ns"] and r["station_ns"] == r["far_ns"])
            result.append(
                [
                    self.t[j],
                    *[number(r, k) for k in ("request_v", "volts")],
                    number(r, "station_ma") if pair else None,
                    number(r, "far_ma") if pair else None,
                    number(r, "velocity_mm_s"),
                    number(r, "x_mm"),
                    r["phase"],
                    r["load"],
                    round(float(self.whine[j]), 1),
                    r["contact_candidate"] == "True",
                    number(r, "dominant_hz"),
                ]
            )
        return result


def trial_approaches(events: list[Row]) -> list[tuple[Row, bool]]:
    """Pair approaches with witnessed returns only by explicit trial ID."""
    # Drive launches are sequence events too, but have no trial identity
    sequence: list[Row] = [
        e for e in events if e["event"] == "sequence" and e.get("trial") is not None
    ]
    returns: set[int] = {e["trial"] for e in sequence if e["phase"] == "moving_return"}
    return [(e, e["trial"] in returns) for e in sequence if e["phase"] == "approach"]


def session_data(
    session: Path, folder: Path, context: Context, threshold: float
) -> Row:
    study: Trial = Trial(folder, features(folder / "shadow.csv"), context, threshold)
    controls: list[int] = study.parked()
    events: list[Row] = [
        json.loads(s) for s in (session / "experiment.jsonl").read_text().splitlines()
    ]
    stops: list[Row] = [e for e in events if e["event"] == "stop"]
    passes: list[Row] = []
    for e, returned in trial_approaches(events):
        # Anchor to camera approach independently of the microphone signal
        i: int = bisect_right(study.stamps, e["camera_ns"] + 120_000_000)
        if not study.indices(i):
            continue
        sample: Row = study.comparison(i, controls)
        sample["trial"] = e["trial"]
        sample["witness"] = bool(
            sample["speed"] is not None
            and sample["speed"] >= 10
            and sum(
                study.rows[k]["sequence"] == "approach" and study.rows[k]["x_mm"] != ""
                for k in study.indices(i)
            )
            >= 4
        )
        sample["return"] = returned
        sample["powered"] = all(
            study.rows[k]["energized"] == "True" for k in study.indices(i)
        )
        passes.append(sample)
    timeline: list[list] = study.timeline()
    request: int = next((k for k, r in enumerate(timeline) if r[1]), 0)
    motion: float | None = next(
        (
            r[0]
            for r in timeline[request:]
            if r[5] is not None
            and abs(r[5]) >= 10
            and r[6] is not None
            and timeline[request][6] is not None
            and abs(r[6] - timeline[request][6]) >= 3
        ),
        None,
    )
    # Keep an early response and the interval of highest measured drive.
    # Neither interval is selected on the basis of the sound.
    loaded: Row | None = None
    early: Row | None = None
    highest: float = -1.0
    for k in range(request, len(timeline) - SPAN):
        if motion is not None and timeline[k + SPAN][0] > motion:
            break
        if study.indices(k) and all(
            r[1] and r[5] is not None and abs(r[5]) < 10 and r[8] == "changed"
            for r in timeline[k : k + SPAN]
        ):
            if early is None:
                early = study.comparison(k, controls)
            measured: list[float] = [
                abs(r[2]) for r in timeline[k : k + SPAN] if r[2] is not None
            ]
            if len(measured) == SPAN and float(np.median(measured)) > highest:
                highest = float(np.median(measured))
                loaded = study.comparison(k, controls)
    supervisor: str | None = None
    log: Path = session.parents[2] / "supervise.log"
    if log.is_file():
        for line in log.read_text().splitlines():
            if line.startswith("{") and '"stop"' in line:
                try:
                    entry: Row = json.loads(line)
                except ValueError:
                    continue
                if (
                    entry.get("event") == "stop"
                    and study.zero <= entry.get("received_ns", 0) <= study.stamps[-1]
                ):
                    supervisor = entry["reason"]
    track: Path = listening_path(folder, "listening")
    duration: float = listening_duration(track)
    cost: Row = json.loads((folder / "overhead.json").read_text())
    # Keep original source stamps for the joins, including changes inside a song
    history: list[Row] = sorted(
        [e for rows in context.groups.values() for e in rows],
        key=lambda e: e["stamp_ns"],
    )
    metadata: Row = json.loads((session / "microphone" / "audio.json").read_text())
    return {
        "capture_error": metadata.get("error"),
        "id": session.name,
        "run": session.parents[2].name.upper(),
        "motor": study.rows[0]["motors"],
        "src": session.name
        + ("/station.mp4" if (folder / "station.mp4").exists() else "/" + track.name),
        "zero": str(study.zero),
        "routes": [
            [round((s - study.zero) / NS, 5), context.at(s)["route"]]
            for s in sorted(
                {e["stamp_ns"] for e in history if e["kind"] in ("output", "spotify")}
            )
        ],
        "context": [[round((e["stamp_ns"] - study.zero) / NS, 4), e] for e in history],
        "gain": cost["playback_gain_db"],
        "duration": duration,
        "request": timeline[request][0] if timeline[request][1] else None,
        "stop": (stops[-1]["received_ns"] - study.zero) / NS if stops else None,
        "reason": stops[-1]["reason"] if stops else None,
        "motion": motion,
        "timeline": timeline,
        "early": early,
        "supervisor": supervisor,
        "loaded": loaded,
        "overhead": cost,
        "passes": passes,
        "parked": [
            study.clip(i)
            for i in controls
            if context.labels and study.conditions(i)["observed"] != UNKNOWN
        ],
        "parked_hits": [
            study.comparison(i, [j for j in controls if j != i])
            for i in controls
            if sustained(study.whine[study.indices(i)], threshold)
        ],
        "controls": len(controls),
        "hits": sum(
            int(sustained(study.whine[study.indices(i)], threshold)) for i in controls
        ),
    }
