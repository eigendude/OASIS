################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import subprocess
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_drivers.process.screen_sessions import AgentCounts
from oasis_drivers.process.screen_sessions import count_agent_sessions
from oasis_drivers.process.screen_sessions import read_agent_counts


def test_agent_monitor_remaps_all_counts_for_host() -> None:
    with patch("oasis_drivers.launch.driver_descriptions.Node") as node:
        DriverDescriptions.add_agent_monitor(LaunchDescription(), "kitchen")
    assert node.call_args.kwargs["executable"] == "agent_monitor"
    assert node.call_args.kwargs["name"] == "agent_monitor_kitchen"
    assert node.call_args.kwargs["remappings"] == [
        ("agents", "kitchen/agents"),
        ("agents/general", "kitchen/agents/general"),
        ("agents/sleeper", "kitchen/agents/sleeper"),
        ("agents/status", "kitchen/agents/status"),
        ("agents/health", "kitchen/agents/health"),
    ]


@pytest.mark.parametrize("returncode", [0, 1])
def test_counts_only_live_marked_sessions(returncode: int) -> None:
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
        counts: AgentCounts = read_agent_counts()
        query.assert_called_once()
    assert counts == AgentCounts(general=7, sleeper=5, status=2, health=1)
    assert counts.total == 15


def test_no_socket_or_screen_means_zero() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="No Sockets found in /run/screen/S-ubuntu."
    )
    with patch("subprocess.run", return_value=result):
        assert read_agent_counts() == AgentCounts()
    with patch("subprocess.run", side_effect=FileNotFoundError):
        assert count_agent_sessions() == 0


def test_directory_error_is_not_a_count() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="Directory is not accessible."
    )
    with patch("subprocess.run", return_value=result):
        with pytest.raises(subprocess.CalledProcessError):
            count_agent_sessions()
