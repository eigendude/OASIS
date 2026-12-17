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

from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.timer import Timer

from oasis_home.wifi.asus import Client
from oasis_home.wifi.asus import Radio
from oasis_home.wifi.asus import poll_router
from oasis_msgs.msg import Wifi
from oasis_msgs.msg import WifiClient
from oasis_msgs.msg import WifiInterface
from oasis_msgs.msg import WifiRadio


def _client(client: Client) -> WifiClient:
    return WifiClient(
        mac=client.mac,
        error=client.error,
        has_rssi_dbm=client.rssi_dbm is not None,
        rssi_dbm=client.rssi_dbm or 0,
        has_last_tx_kbps=client.last_tx_kbps is not None,
        last_tx_kbps=client.last_tx_kbps or 0,
        has_last_rx_kbps=client.last_rx_kbps is not None,
        last_rx_kbps=client.last_rx_kbps or 0,
        has_tx_unicast_bytes=client.tx_unicast_bytes is not None,
        tx_unicast_bytes=client.tx_unicast_bytes or 0,
        has_rx_data_bytes=client.rx_data_bytes is not None,
        rx_data_bytes=client.rx_data_bytes or 0,
        has_tx_retries=client.tx_retries is not None,
        tx_retries=client.tx_retries or 0,
        has_tx_retry_exhausted=client.tx_retry_exhausted is not None,
        tx_retry_exhausted=client.tx_retry_exhausted or 0,
    )


def _radio(radio: Radio) -> WifiRadio:
    return WifiRadio(
        name=radio.name,
        error=radio.error,
        chanspec=radio.chanspec,
        has_channel_busy_pct=radio.channel_busy_pct is not None,
        channel_busy_pct=radio.channel_busy_pct or 0,
        has_in_bss_pct=radio.in_bss_pct is not None,
        in_bss_pct=radio.in_bss_pct or 0,
        has_other_bss_pct=radio.other_bss_pct is not None,
        other_bss_pct=radio.other_bss_pct or 0,
        has_transmit_pct=radio.transmit_pct is not None,
        transmit_pct=radio.transmit_pct or 0,
        has_noise_dbm=radio.noise_dbm is not None,
        noise_dbm=radio.noise_dbm or 0,
        interfaces=[
            WifiInterface(
                name=bss.name,
                error=bss.error,
                associated_clients=len(bss.clients),
                clients=[_client(client) for client in bss.clients],
            )
            for bss in radio.interfaces
        ],
    )


def _poll(target: str, system_id: str) -> Wifi:
    report: Wifi = Wifi(router=target, system_id=system_id)
    try:
        report.radios = [_radio(radio) for radio in poll_router(target)]
    except (OSError, subprocess.TimeoutExpired, ValueError) as err:
        report.error = str(err) or type(err).__name__
    return report


class RouterWifiReporter:
    """Run bounded router polls off the Home Assistant executor thread."""

    def __init__(self, node: Node, target: str, system_id: str) -> None:
        self._node: Node = node
        self._target: str = target
        self._system_id: str = system_id
        self._publisher: Publisher = node.create_publisher(Wifi, f"{system_id}/wifi", 1)
        self._worker: ThreadPoolExecutor = ThreadPoolExecutor(max_workers=1)
        self._pending: Future[Wifi] | None = None
        self._next_poll: float = 0.0
        self._timer: Timer = node.create_timer(1.0, self._tick)

    def close(self) -> None:
        self._timer.cancel()
        self._worker.shutdown(wait=True, cancel_futures=True)

    def _tick(self) -> None:
        if self._pending is not None:
            if not self._pending.done():
                return
            report: Wifi = self._pending.result()
            self._pending = None
            report.header.stamp = self._node.get_clock().now().to_msg()
            local_time: datetime = datetime.now().astimezone()
            report.local_time = local_time.isoformat(timespec="seconds")
            report.local_weekday = local_time.strftime("%A")
            self._publisher.publish(report)

        now: float = time.monotonic()
        if now >= self._next_poll:
            self._next_poll = now + 30.0
            self._pending = self._worker.submit(_poll, self._target, self._system_id)
