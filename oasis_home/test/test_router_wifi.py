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
from pathlib import Path

import pytest

from oasis_home.wifi.asus import POLL_SCRIPT
from oasis_home.wifi.asus import Reading
from oasis_home.wifi.asus import parse_report
from oasis_home.wifi.asus import poll_router


RADIO: str = """version: 4
chspec tx inbss obss nocat nopkt doze txop goodtx badtx glitch badplcp knoise idle busy timestamps
149l 8 27 25 6 17 0 20 2 1 62 11 -97 27 81 3136446
"""
MAC: str = "02:00:00:00:00:01"
STATION: str = """smoothed rssi: -61
rate of last tx pkt: 360000 kbps - 216000 kbps
tx pkts retries: 94
tx pkts retry exhausted: 0
"""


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
    radio, bss, station = poll_router("test-router")
    assert radio.values == {
        "chanspec": "149l",
        "transmit_pct": "8",
        "in_bss_pct": "27",
        "other_bss_pct": "25",
        "noise_dbm": "-97",
        "channel_busy_pct": "81",
    }
    assert bss == Reading("bss/lo/lo", {"associated_clients": "1"})
    assert station == Reading(
        f"station/lo/lo/{MAC}",
        {
            "rssi_dbm": "-61",
            "last_tx_kbps": "360000",
            "tx_retries": "94",
            "tx_retry_exhausted": "0",
        },
    )


def test_partial_report() -> None:
    report: list[Reading] = parse_report(
        f"@radio wl0\nunsupported\n@bss wl0 wl0\n"
        f"@radio wl1\n{RADIO}@bss wl1 wl1.1\n@unavailable\n"
        f"@station wl1 wl1.1 {MAC}\n"
    )
    assert report[0].error
    assert report[1] == Reading("bss/wl0/wl0", {"associated_clients": "0"})
    assert report[2].values["channel_busy_pct"] == "81"
    assert report[3].error and report[4].error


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
