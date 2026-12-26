################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise the rotator through its ROS callbacks without any live outputs."""

from pathlib import Path
from unittest.mock import MagicMock

import pytest
from std_srvs.srv import SetBool

from oasis_control.lighting.lighting_manager import LightingManager
from oasis_msgs.msg import RGB


def test_lego_mode(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    node: MagicMock = MagicMock()
    manager: LightingManager = LightingManager(node)
    cycle: MagicMock = node.create_client.return_value.call_async
    white: MagicMock = node.create_publisher.return_value.publish
    active: RGB = MagicMock()
    active.header.frame_id = "workbench"
    active.r, active.g, active.b = 1.0, 0.2, 0.3
    dark: RGB = MagicMock()
    dark.header.frame_id = "off"
    dark.header.stamp.sec = 1
    dark.header.stamp.nanosec = 0
    dark.r, dark.g, dark.b = 0.0, 0.0, 0.0
    manager._on_rgb_status(active)
    manager._on_rgb_status(dark)
    manager._update_active_lights()
    cycle.assert_called_once()
    cycle.reset_mock()
    white.assert_not_called()

    for _ in range(2):
        assert manager._set_lego_mode(
            SetBool.Request(data=True), SetBool.Response()
        ).success
    assert white.call_count == 2
    assert all(call.args[0].data == "workbench" for call in white.call_args_list)
    cycle.assert_not_called()

    restored: LightingManager = LightingManager(node)
    restored._on_rgb_status(active)
    restored._update_active_lights()
    assert white.call_count == 3
    cycle.assert_not_called()
    assert restored._set_lego_mode(
        SetBool.Request(data=False), SetBool.Response()
    ).success
    cycle.assert_called_once()
    request: MagicMock = cycle.call_args.args[0]
    assert request.light_id == "workbench"
    assert min(request.r, request.g, request.b) < 1.0
    assert max(request.r, request.g, request.b) == 1.0
    assert white.call_count == 3


def test_lego_mode_write_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    blocked: Path = tmp_path / "file"
    blocked.touch()
    monkeypatch.setenv("XDG_STATE_HOME", str(blocked))
    node: MagicMock = MagicMock()
    manager: LightingManager = LightingManager(node)
    assert not manager._set_lego_mode(
        SetBool.Request(data=True), SetBool.Response()
    ).success
    node.create_publisher.return_value.publish.assert_not_called()
