################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_control.ros.configuration import apply_setting


@pytest.mark.parametrize("lost", [0, 1, 3])
def test_lost_startup_response(lost: int) -> None:
    node = Mock()
    client = Mock()
    request = object()
    missing = Mock()
    missing.done.return_value = False
    ready = Mock()
    ready.exception.return_value = None
    client.call_async.side_effect = [missing] * lost + [ready]
    with patch("rclpy.ok", return_value=True), patch(
        "rclpy.spin_until_future_complete"
    ) as spin:
        assert apply_setting(node, client, request) == (lost < 3)
        assert spin.call_count == min(lost + 1, 3)
        assert all(0 < c.kwargs["timeout_sec"] <= 2 for c in spin.call_args_list)
    assert client.remove_pending_request.call_count == lost
    assert all(c.args == (request,) for c in client.call_async.call_args_list)


def test_cold_bridge_discovery() -> None:
    client = Mock()
    client.wait_for_service.side_effect = lambda timeout_sec: 8 <= timeout_sec < 35
    client.call_async.return_value.exception.return_value = None
    with patch("rclpy.spin_until_future_complete"):
        assert apply_setting(Mock(), client, object())
    client.wait_for_service.side_effect = None
    client.wait_for_service.return_value = False
    assert not apply_setting(Mock(), client, object())
    assert client.call_async.call_count == 1
