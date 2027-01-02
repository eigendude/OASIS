################################################################################
#
#  Copyright (C) 2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import signal
import sys
import threading
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest

from oasis_drivers.ros import host_monitors


@pytest.mark.parametrize("failure", ["construct", "spin", "signal"])
def test_shutdown_order(failure: str) -> None:
    manager: MagicMock = MagicMock()
    previous: object = signal.getsignal(signal.SIGTERM)

    def spin(timeout_sec: float) -> None:
        if failure == "spin":
            raise RuntimeError("worker")
        if threading.current_thread() is threading.main_thread():
            signal.raise_signal(signal.SIGTERM)
        else:
            threading.Event().wait(0.01)

    with (
        patch.object(host_monitors, "rclpy", manager.ros),
        patch.dict(
            sys.modules,
            {
                "rclpy.signals": MagicMock(),
                "rclpy.executors": MagicMock(SingleThreadedExecutor=manager.pool),
            },
        ),
        patch.object(host_monitors, "SystemMonitorNode", manager.system),
        patch.object(host_monitors, "AgentMonitorNode", manager.agent),
    ):
        manager.pool.return_value.spin_once.side_effect = spin
        if failure == "construct":
            manager.system.side_effect = RuntimeError("worker")
        if failure == "signal":
            host_monitors.spin_monitors([])
        else:
            with pytest.raises(RuntimeError, match="worker"):
                host_monitors.spin_monitors([])
        assert signal.getsignal(signal.SIGTERM) == previous
        events: list[str] = [event[0] for event in manager.mock_calls]
        if failure == "construct":
            assert events[-2:] == ["agent().destroy_node", "ros.try_shutdown"]
        else:
            assert events[-5:] == [
                "pool().shutdown",
                "pool().shutdown",
                "system().stop",
                "agent().destroy_node",
                "ros.try_shutdown",
            ]
