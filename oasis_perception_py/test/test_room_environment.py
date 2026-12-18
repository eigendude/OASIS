################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline tests of room evidence, matched pairs and independent copies."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest
from oasis_perception.acoustics import air
from oasis_perception.acoustics.air import STEP
from oasis_perception.acoustics.conditions import comparable
from oasis_perception.acoustics.conditions import route
from oasis_perception.acoustics.indoor import trial_approaches
from oasis_perception.acoustics.room_environment import door_pairs
from oasis_perception.acoustics.room_environment import motor_stats
from oasis_perception.acoustics.study_queue import DEST
from oasis_perception.acoustics.study_queue import IDLE
from oasis_perception.acoustics.study_queue import MEDIA
from oasis_perception.acoustics.study_queue import RAW
from oasis_perception.acoustics.study_queue import enqueue
from oasis_perception.acoustics.study_queue import stage_idle
from oasis_perception.acoustics.study_queue import verify_destination
from oasis_perception.acoustics.telemetry import Row


def cycle(start: int) -> Row:
    return {
        "start_ns": start,
        "opened_ns": start + 4 * STEP,
        "closed_ns": start + 9 * STEP,
        "end_ns": start + 14 * STEP,
        "source": "operator",
        "evidence": "fixture",
    }


def test_cycles(tmp_path: Path) -> None:
    labels: list[Row] = [cycle(0), cycle(15 * STEP)]
    file: Path = tmp_path / "observed.jsonl"
    file.write_text("".join(json.dumps(r) + "\n" for r in labels))
    assert air.observations(tmp_path) == labels
    assert air.observed(labels, 4 * STEP - 10, 4 * STEP + 1) == "unknown"
    assert air.observed(labels, 4 * STEP, 5 * STEP) == "open"
    bins: dict[int, dict[str, float]] = {
        i * STEP: {"temperature_degc": 15 if 5 <= i % 15 <= 9 else 22}
        for i in range(1, 30)
    }
    assert air.estimate(labels[:1], bins)["predictions"] == {}
    result: Row = air.estimate(labels, bins)
    for fold in result["folds"]:
        assert fold["delay_s"] == {"open": 30, "closed": 30}
        assert fold["false_transitions"] == 0
        assert fold["unknown_s"] == 30
    # A novel range in the held cycle cannot teach its own classifier
    for i in range(1, 15):
        bins[i * STEP]["temperature_degc"] += 100
    assert air.estimate(labels, bins)["folds"][0]["unknown_s"] == 420
    assert (
        air.score(labels[0], {STEP: "closed", 2 * STEP: "open", 3 * STEP: "closed"})[
            "false_transitions"
        ]
        == 2
    )
    file.write_text(json.dumps({**labels[0], "source": "sound"}) + "\n")
    with pytest.raises(ValueError):
        air.observations(tmp_path)


def test_air_sources_gaps_and_units(tmp_path: Path) -> None:
    sensors: dict[str, Row] = air.inventory(tmp_path)
    rows: list[Row] = [
        {"key": "temperature_degc", "stamp_ns": i * air.NS, "value": i, "unit": "°C"}
        for i in (0, 5, 10, 15, 20, 25, 50)
    ]
    (tmp_path / "air-day.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    data: dict[str, list[Row]] = air.read_air(tmp_path, sensors)
    assert not air.blocks(data, sensors)
    sensors["temperature_degc"]["location"] = "indoor"
    data["eco2_ppm"] = rows
    assert air.blocks(data, sensors) == {STEP: {"temperature_degc": 12.5}}
    history: Row = air.history(data, sensors, 0, 2 * STEP)
    assert history["temperature_degc"]["gaps_ns"] == [[35 * air.NS, 50 * air.NS]]
    assert history["eco2_ppm"]["gaps_ns"] == [[0, 2 * STEP]]
    assert not history["weather.forecast_home.temperature"]["measured"]


def environment() -> Row:
    return {
        "spotify": {
            "state": "playing",
            "device_type": "Computer",
            "device": "MacBook Pro",
            "uri": "song",
            "spotify_volume_pct": 60,
        },
        "output": {
            "transport": "bltn",
            "name": "MacBook Pro Speakers",
            "muted": False,
            "internal_volume_pct": 50,
        },
        "fans": {
            "macbook": {"a": 1400, "b": 1600},
            "vision": {"a": 0, "b": 800, "c": 700, "d": 920},
            "oceanplatform": {"cpu": 600},
        },
    }


def test_fans_routes_and_pairs() -> None:
    a: Row = environment()
    b: Row = environment()
    assert comparable(a, b)
    b["fans"]["vision"]["b"] = 1200
    assert not comparable(a, b)
    b = environment()
    b["fans"]["vision"].pop("d")
    assert not comparable(a, b)
    b = environment()
    b["output"] = {"name": "SAMSUNG", "transport": "hdmi"}
    assert route(b) == "MacBook → Samsung" and not comparable(a, b)
    b["output"]["name"] = "HDMI"
    assert route(b) == "MacBook → HDMI"
    b["spotify"].update(device="Samsung TV", device_type="TV")
    assert route(b) == "Samsung · Spotify Connect" and not comparable(b, b)
    b["spotify"] = {"state": "authorization_required"}
    assert route(b) == "unknown" and not comparable(b, b)
    sample: Row = {"stable": True, "context": a, "observed": "open", "t": 3}
    other: Row = {**sample, "observed": "closed", "t": 50}
    run: Row = {"id": "example", "zero": "500"}
    assert len(door_pairs([{**run, "parked": [sample, other, sample]}])) == 1
    changes: list[Row] = [
        {"observed": "unknown"},
        {"t": 185},
        {"stable": False},
        {"context": b},
    ]
    for edit in changes:
        assert not door_pairs([{**run, "parked": [sample, {**other, **edit}]}])
    result: list[Row] = motor_stats(
        [
            {
                "motor": "01",
                "matched": False,
                "rms": -60,
                "whine": -72,
                "background": {"rms": -65, "whine": -90},
            }
        ]
    )
    assert result[0]["rms"] is None and result[1]["whine"] == 18


def test_destination_requires_rehash(tmp_path: Path) -> None:
    name: str = "20261215T043333.786235Z-cca33a6e"
    session: Path = tmp_path / "sessions" / name
    root: Path = tmp_path / "report"
    queue: Path = tmp_path / "abn-queue"
    remote: Path = tmp_path / "mounted"
    (session / "microphone").mkdir(parents=True)
    (root / name).mkdir(parents=True)
    for filename in RAW:
        (session / filename).write_bytes(b"01")
    for filename in MEDIA:
        (root / name / filename).write_bytes(b"review")
    for filename in ("room.html", "parked.wav"):
        (root / filename).write_bytes(b"root")
    (session / "manifest.yaml").write_text(
        json.dumps(
            {
                "state": "captured",
                "session_id": name,
                "ended_ns": 12,
                "metadata": {"mode": "live"},
            }
        )
    )
    (session / "microphone/audio.pcm").write_bytes(bytes(1920))
    (session / "microphone/audio.jsonl").write_text(
        '{"first":0,"stamp_ns":1,"frames":960}\n'
    )
    (session / "microphone/audio.json").write_text(
        '{"frames":960,"rate":48000,"channels":1,"format":"S16_LE","elapsed_s":0.02}'
    )
    result: Row = {"runs": [{"id": name, "run": "L09"}]}
    enqueue(tmp_path, root, [session], result)
    record: Path = queue / (name + ".json")
    assert json.loads(record.read_text())["destination"] == DEST + name + "/"
    with pytest.raises(ValueError):
        verify_destination(queue, queue, name)
    shutil.copytree(queue / name, remote / name)
    pcm: Path = remote / name / "microphone/audio.flac"
    original: bytes = pcm.read_bytes()
    pcm.write_bytes(b"02")
    with pytest.raises(ValueError):
        verify_destination(queue, remote, name)
    assert json.loads(record.read_text())["state"] == "pending"
    pcm.write_bytes(original)
    verify_destination(queue, remote, name)
    assert json.loads(record.read_text())["state"] == "verified"
    (root / name / "environment.json").write_bytes(b"updated")
    enqueue(tmp_path, root, [session], result)
    assert json.loads(record.read_text())["state"] == "pending"


def test_idle_verification_survives_unchanged_refresh(tmp_path: Path) -> None:
    session: Path = tmp_path / "idle-baseline"
    mic: Path = session / "microphone"
    mic.mkdir(parents=True)
    (session / "manifest.yaml").write_text('{"started_ns":1797305742897285000}')
    (mic / "audio.pcm").write_bytes(bytes(1920))
    (mic / "audio.jsonl").write_text('{"first":0,"stamp_ns":1,"frames":960}\n')
    (mic / "audio.json").write_text(
        '{"frames":960,"rate":48000,"channels":1,"format":"S16_LE","elapsed_s":0.02}'
    )
    fingerprint: Path = tmp_path / "idle-review/fingerprint.csv"
    fingerprint.parent.mkdir()
    fingerprint.write_text("baseline")
    queue: Path = tmp_path / "abn-queue"
    remote: Path = tmp_path / "mounted"
    record: Path = queue / (IDLE + ".json")
    stage_idle(tmp_path)
    shutil.copytree(queue / IDLE, remote / IDLE)
    verify_destination(queue, remote, IDLE)
    stage_idle(tmp_path)
    assert json.loads(record.read_text())["state"] == "verified"
    fingerprint.write_text("new analysis")
    stage_idle(tmp_path)
    assert json.loads(record.read_text())["state"] == "pending"
    assert (mic / "audio.pcm").exists()


def test_trial_approaches_skip_unidentified_sequences() -> None:
    first: Row = {"event": "sequence", "phase": "approach", "trial": 0}
    second: Row = {"event": "sequence", "phase": "approach", "trial": 1}
    events: list[Row] = [
        {"event": "sequence", "phase": "drive_launch"},
        first,
        {"event": "sequence", "phase": "moving_return", "trial": 0},
        second,
        {"event": "sequence", "phase": "approach"},
        {"event": "sequence", "phase": "moving_return"},
        {"event": "sequence", "phase": "moving_return", "trial": None},
    ]
    assert trial_approaches(events) == [(first, True), (second, False)]
