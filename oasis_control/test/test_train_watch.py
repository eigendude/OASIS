################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check durable context and operator notes independently of ROS or a bag."""

from __future__ import annotations

import gzip
import json
import sys
import time
from pathlib import Path
from typing import Any

import pytest

from oasis_control.cli import train_cli
from oasis_control.cli import watch_cli
from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.incidents import Thresholds
from oasis_control.train.record import Record
from oasis_control.train.record import encode
from oasis_control.train.watch import SECOND
from oasis_control.train.watch import Watch
from oasis_control.train.watch import replay


def _run(monkeypatch: pytest.MonkeyPatch, root: Path, *args: str) -> int:
    monkeypatch.setattr(sys, "argv", ["train", *args, "--data-dir", str(root)])
    return train_cli.main()


def test_independent_watch_lease_and_mark(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with session.recording(tmp_path) as recording, session.recording(
        tmp_path, watch=True
    ) as directory:
        with pytest.raises(RuntimeError):
            with session.recording(tmp_path, watch=True):
                pytest.fail("duplicate watch")
        assert session.active(tmp_path) == recording
        assert session.active(tmp_path, watch=True) == directory
        watch: Watch = Watch(directory, time.time_ns(), Thresholds())
        assert _run(monkeypatch, tmp_path, "mark", "3 foot", "failure") == 0
        watch.advance(time.time_ns())
        watch_cli._drain(watch, closing=True)
        assert _run(monkeypatch, tmp_path, "mark", "too late") == 1
        watch.finish()
        row: dict[str, Any] = json.loads((directory / "incidents.jsonl").read_text())
        assert row["kind"] == "operator_note" and row["note"] == "3 foot failure"
        assert row["operator_ns"] <= row["received_ns"]
        assert _run(monkeypatch, tmp_path, "watch", "--stop") == 0
        assert (directory / session.STOP).exists()
        assert not (recording / session.STOP).exists()
    assert _run(monkeypatch, tmp_path, "mark", "no observer") == 1


def test_merged_windows_no_duplicates_and_truncation(tmp_path: Path) -> None:
    watch: Watch = Watch(
        tmp_path, SECOND, Thresholds(discovery_ms=20000, stale_ms=2000), 1, 1
    )
    for t in range(1, 9):
        watch.sample(Record(topics.CHECKERBOARD, t * SECOND, {"data": True}))
        if t in (3, 4, 8):
            watch.mark(t * SECOND, "marker")
    watch.finish()
    clips: list[dict[str, Any]] = [
        json.loads(line) for line in (tmp_path / "clips.jsonl").read_text().splitlines()
    ]
    assert [clip["post_incomplete"] for clip in clips] == [False, True]
    with gzip.open(tmp_path / clips[0]["file"], "rt") as records:
        assert [json.loads(row)["received_ns"] for row in records] == [
            t * SECOND for t in (2, 3, 4, 5)
        ]
    assert json.loads((tmp_path / "report.json").read_text())["annotations"] == 3


def test_offline_cli_no_ros_and_open_incidents(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    folder: Path = tmp_path / "raw"
    folder.mkdir()
    session.save(
        folder, {"state": "closed", "started_ns": SECOND, "ended_ns": 2 * SECOND}
    )
    raw: str = encode(vars(Record(topics.CONDUCTOR, SECOND + 1, {}))) + "\n"
    (folder / "samples.jsonl").write_text(raw)
    config: Path = tmp_path / "config.json"
    config.write_text('{"discovery_ms": 500}')
    monkeypatch.setitem(sys.modules, "oasis_control.nodes.train_watch_node", None)
    assert (
        _run(
            monkeypatch,
            tmp_path,
            "watch",
            "--config",
            str(config),
            "--replay",
            str(folder),
        )
        == 0
    )
    (directory,) = session.destination(tmp_path, True).iterdir()
    report: dict[str, Any] = json.loads((directory / "report.json").read_text())
    assert report["shadow"] and report["status"] == "complete"
    assert report["openings"]["invalid_telemetry"] == 1
    assert report["openings"]["telemetry_gap"] > 0
    assert all(event["closed_ns"] is None for event in report["active"])
    assert (folder / "samples.jsonl").read_text() == raw
    assert len(list(folder.iterdir())) == 2
    config.write_text('{"wrong": 1}')
    assert (
        _run(
            monkeypatch,
            tmp_path,
            "watch",
            "--config",
            str(config),
            "--replay",
            str(folder),
        )
        == 1
    )
    session.save(folder, {"state": "recording"})
    with pytest.raises(ValueError):
        replay(folder, tmp_path, Thresholds())


def test_operator_transitions_stay_outside_incidents(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    watch: Watch = Watch(tmp_path, 0, Thresholds())
    event: str = encode({"phase": "ready", "sequence": 2, "stamp_ns": 25})
    watch.sample(Record(topics.TRACTION_EVENT, 30, {"data": event}))
    for ns in (31, 32):
        watch.sample(Record(topics.STATUS, ns, {"phase": "ready"}))
    watch.finish()
    assert capsys.readouterr().out.count("Press and release A") == 1
    assert not (tmp_path / "incidents.jsonl").read_text()
    saved: dict[str, Any] = json.loads((tmp_path / "transitions.jsonl").read_text())
    assert saved["received_ns"] == 30 and saved["message"]["data"] == event
