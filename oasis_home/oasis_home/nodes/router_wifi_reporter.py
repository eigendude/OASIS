################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

import subprocess
import time
from concurrent.futures import Future
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

from diagnostic_msgs.msg import DiagnosticArray
from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_msgs.msg import KeyValue
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.timer import Timer

from oasis_home.wifi.asus import Reading
from oasis_home.wifi.asus import poll_router


class RouterWifiReporter:
    """Run bounded router polls off the Home Assistant executor thread."""

    def __init__(self, node: Node, target: str) -> None:
        self._node: Node = node
        self._target: str = target
        self._publisher: Publisher = node.create_publisher(DiagnosticArray, "wifi", 1)
        self._worker: ThreadPoolExecutor = ThreadPoolExecutor(max_workers=1)
        self._pending: Future[list[Reading]] | None = None
        self._next_poll: float = 0.0
        self._timer: Timer = node.create_timer(1.0, self._tick)

    def close(self) -> None:
        self._timer.cancel()
        self._worker.shutdown(wait=True, cancel_futures=True)

    def _tick(self) -> None:
        if self._pending is not None:
            if not self._pending.done():
                return
            try:
                readings: list[Reading] = self._pending.result()
            except (OSError, subprocess.TimeoutExpired, ValueError) as err:
                readings = [Reading("router", {}, str(err))]
            self._pending = None
            self._publish(readings)

        now: float = time.monotonic()
        if now >= self._next_poll:
            self._next_poll = now + 30.0
            self._pending = self._worker.submit(poll_router, self._target)

    def _publish(self, readings: list[Reading]) -> None:
        report: DiagnosticArray = DiagnosticArray()
        report.header.stamp = self._node.get_clock().now().to_msg()
        local_time: datetime = datetime.now().astimezone()
        for reading in readings:
            status: DiagnosticStatus = DiagnosticStatus()
            status.name = f"wifi/{reading.name}"
            status.hardware_id = self._target
            status.message = reading.error or "OK"
            status.level = (
                DiagnosticStatus.ERROR if reading.error else DiagnosticStatus.OK
            )
            status.values = [
                KeyValue(key=key, value=value) for key, value in reading.values.items()
            ]
            if reading.name.startswith("radio/"):
                status.values.extend(
                    [
                        KeyValue(
                            key="local_time",
                            value=local_time.isoformat(timespec="seconds"),
                        ),
                        KeyValue(key="local_weekday", value=local_time.strftime("%A")),
                    ]
                )
            report.status.append(status)
        self._publisher.publish(report)
