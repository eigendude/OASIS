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


@pytest.mark.parametrize("failure", ["construct", "signal", "worker"])
def test_shutdown_order(failure: str) -> None:
    manager: MagicMock = MagicMock()
    previous: object = signal.getsignal(signal.SIGTERM)
    started: threading.Event = threading.Event()
    active: threading.Event = threading.Event()

    def spin(timeout_sec: float) -> None:
        if threading.current_thread() is threading.main_thread():
            assert started.wait(2)
            active.set()
            if failure == "signal":
                signal.raise_signal(signal.SIGTERM)
        else:
            started.set()
            if failure == "worker":
                assert active.wait(2)
                raise MemoryError("worker")
        threading.Event().wait(0.005)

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
            with pytest.raises((RuntimeError, MemoryError), match="worker"):
                host_monitors.spin_monitors([])
        assert signal.getsignal(signal.SIGTERM) == previous
        events: list[str] = [event[0] for event in manager.mock_calls]
        assert events[-1] == "ros.try_shutdown"
        assert events.count("agent().destroy_node") == manager.agent.call_count
        assert events.count("system().destroy_node") == int(failure != "construct")
        assert events.count("pool().shutdown") == manager.pool.call_count


@pytest.mark.parametrize("interrupted", [False, True])
def test_restart_only_affected_node(interrupted: bool) -> None:
    manager: MagicMock = MagicMock()
    stopped: bool = False

    def stop(*args: object, **kwargs: object) -> None:
        nonlocal stopped
        stopped = True

    with (
        patch.object(host_monitors, "rclpy", manager.ros),
        patch.dict(
            sys.modules,
            {"rclpy.executors": MagicMock(SingleThreadedExecutor=manager.pool)},
        ),
        patch.object(host_monitors.time, "sleep") as pause,
        patch.object(host_monitors.logging, "exception") as report,
    ):
        first: MagicMock = MagicMock()
        second: MagicMock = MagicMock()
        manager.pool.side_effect = [first, second]
        first.spin_once.side_effect = RuntimeError("callback")
        second.spin_once.side_effect = stop
        if interrupted:
            pause.side_effect = stop
        host_monitors._serve(manager.agent, lambda: stopped)
        report.assert_called_once()
        first.shutdown.assert_called_once()
        assert manager.agent.call_count == 2 - int(interrupted)
        assert (
            manager.agent.return_value.destroy_node.call_count
            == manager.agent.call_count
        )
        assert pause.call_count == (1 if interrupted else 6)
        assert second.shutdown.called != interrupted
        manager.ros.try_shutdown.assert_not_called()
