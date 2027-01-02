################################################################################
#
#  Copyright (C) 2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent timer callbacks sharing a single host discovery participant."""

import signal
from concurrent.futures import Future
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from types import FrameType

import rclpy

from oasis_drivers.nodes.agent_monitor_node import AgentMonitorNode
from oasis_drivers.nodes.system_monitor_node import SystemMonitorNode


def spin_monitors(args: list[str] | None) -> None:
    """Propagate either node's failure to the existing launch respawn policy."""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    stopping: bool = False

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stopping
        stopping = True

    with ExitStack() as cleanup:
        for sig in (signal.SIGTERM, signal.SIGINT):
            cleanup.callback(signal.signal, sig, signal.signal(sig, stop))
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        agent: AgentMonitorNode = AgentMonitorNode()
        cleanup.callback(agent.destroy_node)
        monitor: SystemMonitorNode = SystemMonitorNode()
        cleanup.callback(monitor.stop)
        # Let each spin finish before destroying its wait set. A slow
        # Screen query must not serialize the other node's telemetry.
        activity: SingleThreadedExecutor = SingleThreadedExecutor()
        cleanup.callback(activity.shutdown)
        telemetry: SingleThreadedExecutor = SingleThreadedExecutor()
        cleanup.callback(telemetry.shutdown)
        activity.add_node(agent)
        telemetry.add_node(monitor)

        def poll_activity() -> None:
            while not stopping and rclpy.ok():
                # Check shutdown at the faster monitor period (seconds)
                activity.spin_once(timeout_sec=0.5)

        with ThreadPoolExecutor(max_workers=1) as worker:
            task: Future[None] = worker.submit(poll_activity)
            try:
                while not stopping and not task.done() and rclpy.ok():
                    telemetry.spin_once(timeout_sec=0.5)
            finally:
                stopping = True
            task.result()
