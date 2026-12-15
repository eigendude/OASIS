################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

import os
import subprocess
from datetime import datetime
from pathlib import Path
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_home.wifi.asus import POLL_SCRIPT
from oasis_home.wifi.asus import Radio
from oasis_home.wifi.asus import parse_report
from oasis_home.wifi.asus import poll_router


RADIO: str = """version: 4
chspec tx inbss obss nocat nopkt doze txop goodtx badtx glitch badplcp knoise idle busy timestamps
149l 8 27 25 6 17 0 20 2 1 62 11 -97 27 81 3136446
"""
MAC: str = "02:00:00:00:00:01"
STATION: str = """smoothed rssi: -85
tx ucast bytes: 194342945761
rx data bytes: 7509916431
rate of last rx pkt: 400000 kbps
rate of last tx pkt: 360000 kbps - 216000 kbps
tx pkts retries: 94
tx pkts retry exhausted: 0
"""


SNAPSHOT: str = (
    "@radio wl0\nunsupported\n@bss wl0 wl0\n"
    f"@bss wl0 wl0.1\nassoclist {MAC}\n@station wl0 wl0.1 {MAC}\n"
    "tx pkts retries: 4294967296\n"
    f"@radio wl1\n{RADIO}@bss wl1 wl1\n@unavailable\n"
    f"@bss wl1 wl1.1\nassoclist {MAC}\n@station wl1 wl1.1 {MAC}\n{STATION}"
)


def test_snapshot_from_router_shell(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts: dict[str, str] = {
        "ssh": "exec sh -s",
        "nvram": '[ "$2" != wl_ifnames ] || echo lo',
        "wl": f"""case "$3" in
        chanim_stats) printf '%s' '{RADIO}' ;;
        assoclist) echo 'assoclist {MAC}' ;;
        sta_info) [ "$4" = '{MAC}' ] && printf '%s' '{STATION}' ;;
        *) exit 1 ;;
        esac""",
    }
    for name, body in scripts.items():
        script: Path = tmp_path / name
        script.write_text(f"#!/bin/sh\n{body}\n")
        script.chmod(0o700)
    monkeypatch.setenv("PATH", f"{tmp_path}:{os.environ['PATH']}")
    (radio,) = poll_router("test-router")
    assert radio.name == "lo" and not radio.error
    assert radio.chanspec == "149l"
    assert radio.transmit_pct == 8
    assert radio.in_bss_pct == 27
    assert radio.other_bss_pct == 25
    assert radio.noise_dbm == -97
    assert radio.channel_busy_pct == 81
    (bss,) = radio.interfaces
    assert bss.name == "lo" and not bss.error
    (client,) = bss.clients
    assert client.mac == MAC and not client.error
    assert client.rssi_dbm == -85
    assert client.last_tx_kbps == 360000
    assert client.last_rx_kbps == 400000
    assert client.tx_unicast_bytes == 194342945761
    assert client.rx_data_bytes == 7509916431
    assert client.tx_retries == 94
    assert client.tx_retry_exhausted == 0


def test_partial_report() -> None:
    first, second = parse_report(SNAPSHOT)
    assert first.error
    empty, partial = first.interfaces
    assert partial.clients[0].tx_retries == 2**32
    assert not empty.error and empty.clients == []
    assert second.channel_busy_pct == 81
    failed, connected = second.interfaces
    assert failed.error and failed.clients == []
    assert connected.name == "wl1.1"
    assert connected.clients[0].tx_unicast_bytes == 194342945761


def test_per_association_availability() -> None:
    (radio,) = parse_report(
        f"@radio wl1\nchspec busy knoise\n149l 0 n/a\n"
        f"@bss wl1 wl1\nassoclist {MAC}\n"
        f"@station wl1 wl1 {MAC}\ntx pkts retries: 0\nrx data bytes: -1\n"
        f"@bss wl1 wl1.1\nassoclist {MAC}\n"
        f"@station wl1 wl1.1 {MAC}\n@unavailable\n"
    )
    assert radio.channel_busy_pct == 0 and radio.noise_dbm is None
    primary, guest = radio.interfaces
    (client,) = primary.clients
    assert not client.error and client.tx_retries == 0
    assert client.rx_data_bytes is None and client.rssi_dbm is None
    assert not guest.error and guest.clients[0].error


def test_published_snapshot() -> None:
    pytest.importorskip("rclpy")
    from builtin_interfaces.msg import Time
    from rclpy.serialization import deserialize_message
    from rclpy.serialization import serialize_message

    from oasis_home.nodes.router_wifi_reporter import RouterWifiReporter
    from oasis_msgs.msg import Wifi

    node: Mock = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=42)
    reporter: RouterWifiReporter = RouterWifiReporter(node, "test-router", "upstairs")
    node.create_publisher.assert_called_once_with(Wifi, "upstairs/wifi", 1)
    readings: list[Radio] = parse_report(SNAPSHOT)
    with patch(
        "oasis_home.nodes.router_wifi_reporter.poll_router",
        side_effect=[readings, OSError("SSH failed")],
    ) as poll, patch("oasis_home.nodes.router_wifi_reporter.time.monotonic") as now:
        try:
            now.return_value = 0.0
            reporter._tick()
            assert reporter._pending is not None
            reporter._pending.result(timeout=5)
            now.return_value = 29.0
            reporter._tick()
            poll.assert_called_once_with("test-router")
            now.return_value = 30.0
            reporter._tick()
            assert reporter._pending is not None
            reporter._pending.result(timeout=5)
            reporter._tick()
        finally:
            reporter.close()
    success, failure = node.create_publisher.return_value.publish.call_args_list
    report: Wifi = deserialize_message(serialize_message(success.args[0]), Wifi)
    assert report.header.stamp.sec == 42
    assert report.router == "test-router" and report.system_id == "upstairs"
    assert report.local_weekday == datetime.fromisoformat(report.local_time).strftime(
        "%A"
    )
    assert not report.error
    first, second = report.radios
    assert first.error and not first.has_noise_dbm
    assert second.name == "wl1" and second.has_noise_dbm and second.noise_dbm == -97
    empty, partial = first.interfaces
    (incomplete,) = partial.clients
    assert not incomplete.error and not incomplete.has_rssi_dbm
    assert incomplete.has_tx_retries and incomplete.tx_retries == 2**32
    failed, connected = second.interfaces
    assert empty.associated_clients == 0 and not empty.error
    assert failed.associated_clients == 0 and failed.error
    assert connected.name == "wl1.1" and connected.associated_clients == 1
    (client,) = connected.clients
    assert client.mac == MAC
    assert client.has_tx_unicast_bytes and client.tx_unicast_bytes == 194342945761
    assert client.has_rx_data_bytes and client.rx_data_bytes == 7509916431
    assert client.has_rssi_dbm and client.rssi_dbm == -85
    assert client.has_last_tx_kbps and client.last_tx_kbps == 360000
    assert client.has_last_rx_kbps and client.last_rx_kbps == 400000
    assert client.has_tx_retry_exhausted and client.tx_retry_exhausted == 0
    assert failure.args[0].error == "SSH failed" and not failure.args[0].radios
    assert failure.args[0].local_time


def test_auth_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    def deny(args: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        assert "BatchMode=yes" in args and "StrictHostKeyChecking=yes" in args
        assert kwargs["timeout"] and kwargs["input"] == POLL_SCRIPT
        return subprocess.CompletedProcess(
            args, 255, "", "Permission denied (publickey)."
        )

    monkeypatch.setattr(subprocess, "run", deny)
    with pytest.raises(OSError, match="Permission denied"):
        poll_router("test-router")


def test_missing_radio() -> None:
    with pytest.raises(ValueError, match="no radio"):
        parse_report("busy 0\n")
