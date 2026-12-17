################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

import re
import subprocess
from dataclasses import dataclass
from dataclasses import field


# Read counters on the serving channels, including clients on virtual APs
POLL_SCRIPT: str = """\
set -eu
radios=$(nvram get wl_ifnames)
[ -n "$radios" ] || { echo "No wireless interfaces in wl_ifnames" >&2; exit 1; }
unit=0
for radio in $radios; do
    printf '@radio %s\\n' "$radio"
    wl -i "$radio" chanim_stats || echo '@unavailable'
    for bss in "$radio" $(nvram get "wl${unit}_vifs"); do
        [ "$bss" = "$radio" ] || [ -d "/sys/class/net/$bss" ] || continue
        printf '@bss %s %s\\n' "$radio" "$bss"
        if stations=$(wl -i "$bss" assoclist); then
            printf '%s\\n' "$stations"
            printf '%s\\n' "$stations" | while read -r tag mac rest; do
                [ "$tag" = assoclist ] || continue
                printf '@station %s %s %s\\n' "$radio" "$bss" "$mac"
                wl -i "$bss" sta_info "$mac" || echo '@unavailable'
            done
        else
            echo '@unavailable'
        fi
    done
    unit=$((unit + 1))
done
"""

MAC_PATTERN: str = r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}"
UNAVAILABLE: str = "Unavailable"
DBM_RANGE: tuple[int, int] = (-(2**15), 2**15 - 1)
PERCENT_RANGE: tuple[int, int] = (0, 100)
RATE_RANGE: tuple[int, int] = (0, 2**32 - 1)
COUNTER_RANGE: tuple[int, int] = (0, 2**64 - 1)

# Station label, field name and allowed integer range
STATION_FIELDS: dict[str, tuple[str, tuple[int, int]]] = {
    "smoothed rssi": ("rssi_dbm", DBM_RANGE),
    "rate of last tx pkt": ("last_tx_kbps", RATE_RANGE),
    "rate of last rx pkt": ("last_rx_kbps", RATE_RANGE),
    "tx ucast bytes": ("tx_unicast_bytes", COUNTER_RANGE),
    "rx data bytes": ("rx_data_bytes", COUNTER_RANGE),
    "tx pkts retries": ("tx_retries", COUNTER_RANGE),
    "tx pkts retry exhausted": ("tx_retry_exhausted", COUNTER_RANGE),
}


@dataclass(slots=True)
class Client:
    """One association, including stations whose statistics could not be read."""

    mac: str
    error: str = UNAVAILABLE
    rssi_dbm: int | None = None
    last_tx_kbps: int | None = None
    last_rx_kbps: int | None = None
    tx_unicast_bytes: int | None = None
    rx_data_bytes: int | None = None
    tx_retries: int | None = None
    tx_retry_exhausted: int | None = None


@dataclass(slots=True)
class Interface:
    """One BSS and its association list, independent of station query success."""

    name: str
    error: str = ""
    clients: list[Client] = field(default_factory=list)


@dataclass(slots=True)
class Radio:
    """Serving channel and BSS interfaces on one physical radio."""

    name: str
    error: str = UNAVAILABLE
    chanspec: str = ""
    channel_busy_pct: int | None = None
    in_bss_pct: int | None = None
    other_bss_pct: int | None = None
    transmit_pct: int | None = None
    noise_dbm: int | None = None
    interfaces: list[Interface] = field(default_factory=list)


def _number(value: str, limits: tuple[int, int]) -> int | None:
    """Ignore unsupported values and numbers outside the message field range."""
    if not re.fullmatch(r"[+-]?\d{1,20}", value):
        return None
    number: int = int(value)
    return number if limits[0] <= number <= limits[1] else None


def _radio(name: str, lines: list[str]) -> Radio:
    if "@unavailable" in lines:
        return Radio(name)
    for header, row in zip(lines, lines[1:]):
        columns: list[str] = header.split()
        data: list[str] = row.split()
        if columns[:1] != ["chspec"] or len(columns) != len(data):
            continue
        fields: dict[str, str] = dict(zip(columns, data))
        return Radio(
            name=name,
            error="",
            chanspec=fields["chspec"],
            channel_busy_pct=_number(fields.get("busy", ""), PERCENT_RANGE),
            in_bss_pct=_number(fields.get("inbss", ""), PERCENT_RANGE),
            other_bss_pct=_number(fields.get("obss", ""), PERCENT_RANGE),
            transmit_pct=_number(fields.get("tx", ""), PERCENT_RANGE),
            noise_dbm=_number(fields.get("knoise", ""), DBM_RANGE),
        )
    return Radio(name)


def _station(client: Client, lines: list[str]) -> None:
    if "@unavailable" in lines:
        return
    for line in lines:
        label, _, value = line.strip().partition(":")
        if label not in STATION_FIELDS:
            continue
        key, limits = STATION_FIELDS[label]
        match: re.Match[str] | None = re.match(r"\s*([+-]?\d+)\b", value)
        number: int | None = _number(match[1], limits) if match else None
        if number is not None:
            setattr(client, key, number)
            client.error = ""


def _interface(name: str, lines: list[str]) -> Interface:
    interface: Interface = Interface(name)
    for line in lines:
        if not line.strip():
            continue
        match: re.Match[str] | None = re.fullmatch(
            rf"assoclist\s+({MAC_PATTERN})", line.strip()
        )
        if not match:
            return Interface(name, error=UNAVAILABLE)
        interface.clients.append(Client(match[1]))
    return interface


def parse_report(output: str) -> list[Radio]:
    radios: dict[str, Radio] = {}
    stations: dict[tuple[str, str, str], Client] = {}
    sections: list[str] = re.split(r"(?m)^@(?=radio |bss |station )", output)
    for section in sections[1:]:
        title, _, body = section.partition("\n")
        lines: list[str] = body.splitlines()
        match title.split():
            case ["radio", name]:
                radios[name] = _radio(name, lines)
            case ["bss", name, bss] if name in radios:
                interface: Interface = _interface(bss, lines)
                radios[name].interfaces.append(interface)
                for client in interface.clients:
                    stations[name, bss, client.mac] = client
            case ["station", name, bss, mac] if (name, bss, mac) in stations:
                _station(stations[name, bss, mac], lines)
    if not radios:
        raise ValueError("Router returned no radio report")
    return list(radios.values())


def poll_router(target: str) -> list[Radio]:
    result: subprocess.CompletedProcess[str] = subprocess.run(
        [
            "ssh",
            "-T",
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "ConnectTimeout=4",
            "-o",
            "ClearAllForwardings=yes",
            "--",
            target,
            "sh -s",
        ],
        input=POLL_SCRIPT,
        capture_output=True,
        text=True,
        errors="replace",
        timeout=20,
    )
    if result.returncode:
        detail: str = (
            result.stderr.strip().splitlines()[-1] if result.stderr.strip() else ""
        )
        raise OSError(f"SSH exited {result.returncode}: {detail}")
    return parse_report(result.stdout)
