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

import logging
import signal
import time
from collections.abc import Callable
from concurrent.futures import Future
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from types import FrameType

import rclpy

from oasis_drivers.nodes.agent_monitor_node import AgentMonitorNode
from oasis_drivers.nodes.system_monitor_node import SystemMonitorNode


def _serve(
    make: Callable[[], AgentMonitorNode | SystemMonitorNode],
    stopping: Callable[[], bool],
) -> None:
    """Restart a failed callback loop without interrupting the other node."""
    from rclpy.executors import SingleThreadedExecutor

    while not stopping() and rclpy.ok():
        with ExitStack() as cleanup:
            monitor: AgentMonitorNode | SystemMonitorNode = make()
            cleanup.callback(monitor.destroy_node)
            executor: SingleThreadedExecutor = SingleThreadedExecutor()
            cleanup.callback(executor.shutdown)
            executor.add_node(monitor)
            try:
                while not stopping() and rclpy.ok():
                    executor.spin_once(timeout_sec=0.5)
                return
            except MemoryError:
                raise
            except Exception:
                if stopping() or not rclpy.ok():
                    raise
                logging.exception(
                    "Restarting %s after spin failure", monitor.get_name()
                )

        # Match the launch respawn delay. Check for signals while waiting.
        for _ in range(6):
            if stopping() or not rclpy.ok():
                return
            time.sleep(0.5)


def spin_monitors(args: list[str] | None) -> None:
    """Leave construction and shared failures to the existing launch respawn policy."""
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
        # Join before tearing down the shared context. The worker owns its
        # wait set, timers and node throughout each incarnation.
        with ThreadPoolExecutor(max_workers=1) as worker:
            task: Future[None] = worker.submit(
                _serve, AgentMonitorNode, lambda: stopping
            )
            try:
                _serve(SystemMonitorNode, lambda: stopping or task.done())
            finally:
                stopping = True
            task.result()
