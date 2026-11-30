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

from oasis_drivers.process.screen_sessions import count_agent_sessions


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
7 Sockets in /run/screen/S-ubuntu.
"""
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], returncode, stdout=listing
    )
    with patch("subprocess.run", return_value=result):
        assert count_agent_sessions() == 2


def test_no_socket_or_screen_means_zero() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="No Sockets found in /run/screen/S-ubuntu."
    )
    with patch("subprocess.run", return_value=result):
        assert count_agent_sessions() == 0
    with patch("subprocess.run", side_effect=FileNotFoundError):
        assert count_agent_sessions() == 0


def test_directory_error_is_not_a_count() -> None:
    result: subprocess.CompletedProcess[str] = subprocess.CompletedProcess(
        ["screen", "-ls"], 1, stdout="Directory is not accessible."
    )
    with patch("subprocess.run", return_value=result):
        with pytest.raises(subprocess.CalledProcessError):
            count_agent_sessions()
