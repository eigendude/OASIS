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


# Read counters on the serving channels, including clients on virtual APs
POLL_SCRIPT: str = """\
set -eu
radios=$(nvram get wl_ifnames)
[ -n "$radios" ] || { echo "No wireless interfaces in wl_ifnames" >&2; exit 1; }
unit=0
for radio in $radios; do
    printf '@radio %s\\n' "$radio"
    wl -i "$radio" chanim_stats || :
    for bss in "$radio" $(nvram get "wl${unit}_vifs"); do
        [ "$bss" = "$radio" ] || [ -d "/sys/class/net/$bss" ] || continue
        printf '@bss %s %s\\n' "$radio" "$bss"
        if stations=$(wl -i "$bss" assoclist); then
            printf '%s\\n' "$stations"
            printf '%s\\n' "$stations" | while read -r tag mac rest; do
                [ "$tag" = assoclist ] || continue
                printf '@station %s %s %s\\n' "$radio" "$bss" "$mac"
                wl -i "$bss" sta_info "$mac" || :
            done
        else
            echo '@unavailable'
        fi
    done
    unit=$((unit + 1))
done
"""

RADIO_FIELDS: dict[str, str] = {
    "chspec": "chanspec",
    "busy": "channel_busy_pct",
    "inbss": "in_bss_pct",
    "obss": "other_bss_pct",
    "tx": "transmit_pct",
    "knoise": "noise_dbm",
}

STATION_FIELDS: dict[str, str] = {
    "smoothed rssi": "rssi_dbm",
    "rate of last tx pkt": "last_tx_kbps",
    "rate of last rx pkt": "last_rx_kbps",
    "tx ucast bytes": "tx_unicast_bytes",
    "rx data bytes": "rx_data_bytes",
    "tx pkts retries": "tx_retries",
    "tx pkts retry exhausted": "tx_retry_exhausted",
}

MAC_PATTERN: str = r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}"


@dataclass
class Reading:
    """One radio, BSS, or station and the fields available for this sample."""

    name: str
    values: dict[str, str]
    error: str = ""


def _radio(lines: list[str]) -> dict[str, str]:
    for header, row in zip(lines, lines[1:]):
        columns: list[str] = header.split()
        data: list[str] = row.split()
        if columns[:1] != ["chspec"] or len(columns) != len(data):
            continue
        fields: dict[str, str] = dict(zip(columns, data))
        if not re.fullmatch(r"[-+]?\d+", fields.get("busy", "")):
            continue
        return {
            name: fields[key]
            for key, name in RADIO_FIELDS.items()
            if key in fields
            and (key == "chspec" or re.fullmatch(r"-?\d+", fields[key]))
        }
    return {}


def _station(lines: list[str]) -> dict[str, str]:
    values: dict[str, str] = {}
    for line in lines:
        label, _, value = line.strip().partition(":")
        key: str | None = STATION_FIELDS.get(label)
        match: re.Match[str] | None = re.match(r"\s*(-?\d+)\b", value)
        if key and match:
            values[key] = match[1]
    return values


def parse_report(output: str) -> list[Reading]:
    readings: list[Reading] = []
    sections: list[str] = re.split(r"(?m)^@(?=radio |bss |station )", output)
    for section in sections[1:]:
        title, _, body = section.partition("\n")
        kind, *path = title.split()
        lines: list[str] = body.splitlines()
        values: dict[str, str]
        if kind == "radio" and len(path) == 1:
            values = _radio(lines)
        elif kind == "bss" and len(path) == 2:
            macs: list[str] = re.findall(rf"(?m)^assoclist ({MAC_PATTERN})\s*$", body)
            valid: bool = all(
                not line.strip()
                or re.fullmatch(rf"assoclist {MAC_PATTERN}", line.strip())
                for line in lines
            )
            values = {"associated_clients": str(len(macs))} if valid else {}
        elif kind == "station" and len(path) == 3:
            values = _station(lines)
        else:
            continue
        readings.append(
            Reading("/".join([kind, *path]), values, "" if values else "Unavailable")
        )
    if not any(item.name.startswith("radio/") for item in readings):
        raise ValueError("Router returned no radio report")
    return readings


def poll_router(target: str) -> list[Reading]:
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
