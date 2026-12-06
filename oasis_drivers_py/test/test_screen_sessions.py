################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import json
import subprocess
from pathlib import Path
from typing import Any
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_drivers.process.agent_activity import activity_snapshot
from oasis_drivers.process.screen_sessions import read_agent_sessions


def test_agent_monitor_remaps_only_activity_for_host() -> None:
    with patch("oasis_drivers.launch.driver_descriptions.Node") as node:
        DriverDescriptions.add_agent_monitor(LaunchDescription(), "kitchen")
    assert node.call_args.kwargs["executable"] == "agent_monitor"
    assert node.call_args.kwargs["name"] == "agent_monitor_kitchen"
    assert node.call_args.kwargs["remappings"] == [
        ("agents/activity", "kitchen/agents/activity"),
    ]


@pytest.mark.parametrize("returncode", [0, 1])
def test_reads_only_live_marked_sessions(returncode: int) -> None:
    listing: str = """There are screens on:
    101.oasis-agent-hud   (Detached)
    102.oasis-agent-build (11/30/26 01:45:08)  (Attached)
    103.pts-0.nas         (Attached)
    104.oasis-agent-old   (Dead ???)
    105.my-oasis-agent-x  (Detached)
    106.oasis-agent-      (Detached)
    107.oasis-provision   (Detached)
    108.oasis-agent-sleep           (Detached)
    109.oasis-agent-sleeper-once    (Attached)
    110.oasis-agent-ready           (Multi, detached)
    111.oasis-agent-status          (Detached)
    112.oasis-agent-status-fleet    (Attached)
    113.oasis-agent-statuspage      (Detached)
    114.oasis-agent-sleeper         (Detached)
    115.oasis-agent-sleep-test      (Detached)
    116.oasis-agent-sleepy          (Detached)
    117.oasis-agent-ready-build     (Detached)
    118.oasis-agent-check-status    (Detached)
    119.oasis-agent-sleep-old       (Dead ???)
    120.oasis-agent-health-842      (Detached)
    121.oasis-agent-healthcare      (Detached)
21 Sockets in /run/screen/S-ubuntu.
"""
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], returncode, stdout=listing
    )
    with patch("subprocess.run", return_value=result) as query:
        sessions: list[tuple[int, str]] = read_agent_sessions()
        query.assert_called_once()
    assert sessions == [
        (101, "hud"),
        (102, "build"),
        (108, "sleep"),
        (109, "sleeper-once"),
        (110, "ready"),
        (111, "status"),
        (112, "status-fleet"),
        (113, "statuspage"),
        (114, "sleeper"),
        (115, "sleep-test"),
        (116, "sleepy"),
        (117, "ready-build"),
        (118, "check-status"),
        (120, "health-842"),
        (121, "healthcare"),
    ]


def test_no_socket_or_screen_means_no_sessions() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="No Sockets found in /run/screen/S-ubuntu."
    )
    with patch("subprocess.run", return_value=result):
        assert read_agent_sessions() == []
    with patch("subprocess.run", side_effect=FileNotFoundError):
        assert read_agent_sessions() == []


def test_inaccessible_screen_directory_raises() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="Directory is not accessible."
    )
    with patch("subprocess.run", return_value=result):
        with pytest.raises(subprocess.CalledProcessError):
            read_agent_sessions()


def test_snapshot_orders_runs_and_only_relays_camera_metadata(tmp_path: Path) -> None:
    active: Path = tmp_path / "active"
    active.mkdir()
    run: dict[str, Any] = {
        "id": "camera",
        "role": "health",
        "emoji": "📷",
        "label": "Falcon",
        "started": 123.5,
    }
    other: dict[str, Any] = dict(run, id="second", started=124.0)
    evidence: dict[str, Any] = {
        "stream": "Falcon HD",
        "observed": 125.0,
        "frame_age_s": 0.2,
        "image": "unused",
        "frames": 9,
        "fps": 7.5,
        "window_s": 1.2,
    }
    (active / "13.oasis-agent-build.json").write_text(json.dumps(run))
    (active / "13.oasis-agent-build.evidence.json").write_text(json.dumps(evidence))
    (active / "health-10.json").write_text(json.dumps(other))
    (active / "orphan.json").write_text(json.dumps(other))
    last: dict[str, Any] = dict(other, finished=124.5, code=2)
    (tmp_path / "last.json").write_text(json.dumps(last))
    snapshot: dict[str, Any] = activity_snapshot(
        [(10, "health-10"), (13, "build")], tmp_path, 126.0, {}
    )
    assert snapshot == {
        "stamp": 126.0,
        "active": [
            dict(
                run,
                evidence={
                    "stream": "Falcon HD",
                    "observed": 125.0,
                    "frame_age_s": 0.2,
                    "max_gap_s": None,
                    "frames": 9,
                    "fps": 7.5,
                    "window_s": 1.2,
                },
            ),
            other,
        ],
        "last": last,
    }


def test_snapshot_handles_legacy_and_interrupted_writes(tmp_path: Path) -> None:
    (tmp_path / "last.json").write_text("{")
    with patch("psutil.Process") as process:
        process.return_value.create_time.return_value = 4.0
        snapshot: dict[str, Any] = activity_snapshot([(20, "ready")], tmp_path, 6.0, {})
    assert snapshot["active"] == [
        {
            "id": "20.ready",
            "role": "sleeper",
            "emoji": "🛏️",
            "label": "ready",
            "started": 4.0,
        }
    ]
    assert snapshot["last"] is None
    assert activity_snapshot([], tmp_path, 6.0, {})["active"] == []


def test_snapshot_keeps_custom_icon_until_screen_exits(tmp_path: Path) -> None:
    active: Path = tmp_path / "active"
    active.mkdir()
    record: Path = active / "health-10.json"
    run: dict[str, Any] = {
        "id": "one",
        "role": "health",
        "emoji": "📷",
        "label": "Camera",
        "started": 3.0,
    }
    record.write_text(json.dumps(run))
    sessions: list[tuple[int, str]] = [(18, "health-10")]
    previous: dict[tuple[int, str], dict[str, Any]] = {}
    assert activity_snapshot(sessions, tmp_path, 4.0, previous)["active"] == [run]
    record.unlink()
    assert activity_snapshot(sessions, tmp_path, 5.0, previous)["active"] == [run]
    assert activity_snapshot([], tmp_path, 6.0, previous)["active"] == []
    assert previous == {}
    with patch("psutil.Process") as process:
        process.return_value.create_time.return_value = 7.0
        assert (
            activity_snapshot(sessions, tmp_path, 8.0, previous)["active"][0]["emoji"]
            == "❤️"
        )


def test_codex_activity_expires_when_its_watcher_stops(tmp_path: Path) -> None:
    record: Path = tmp_path / "codex.json"
    record.write_text(json.dumps({"stamp": 100, "rss_kib": 1024, "thinking": 2}))
    assert activity_snapshot([], tmp_path, 101, {})["codex"] == {
        "rss_kib": 1024,
        "thinking": 2,
    }
    record.write_text(
        json.dumps({"stamp": 100, "rss_kib": 1024, "thinking": 2, "unread": 3})
    )
    assert activity_snapshot([], tmp_path, 101, {})["codex"]["unread"] == 3
    assert "codex" not in activity_snapshot([], tmp_path, 110, {})
