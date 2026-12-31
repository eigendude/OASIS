#!/usr/bin/env python3
################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Pair Door's USB-attached Uno using a local NetworkManager profile."""

import argparse
import secrets
import socket
import struct
import subprocess
import tempfile
from pathlib import Path


OFFSET: int = 64
LAYOUT: struct.Struct = struct.Struct("<4s4s32s33s64s")
SERIAL: str = "FAB7FF60FC852AF484FD"
PORT: int = 31335


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ssid", help="2.4 GHz network for the Uno")
    parser.add_argument("profile", help="local profile with the same passphrase")
    args: argparse.Namespace = parser.parse_args()
    tty: Path = Path(f"/dev/serial/by-id/usb-ATMEL_mEDBG_CMSIS-DAP_{SERIAL}-if01")
    if socket.gethostname() != "door" or not tty.exists():
        raise SystemExit("Expected Door and its lab Uno")
    devices: bytes = subprocess.check_output(["lsusb", "-d", "03eb:2145"])
    if len(devices.splitlines()) != 1:
        raise SystemExit("Expected a single mEDBG programmer")
    if (
        subprocess.run(
            ["systemctl", "is-active", "--quiet", "oasis_drivers"]
        ).returncode
        == 0
        or subprocess.run(["sudo", "-n", "fuser", str(tty)]).returncode != 1
    ):
        raise SystemExit("Stop the bridge before provisioning")

    interface: str = subprocess.check_output(
        ["nmcli", "-g", "IP4.ADDRESS", "device", "show", "wlan0"], text=True
    ).strip()
    address: bytes = socket.inet_aton(interface.split("/")[0])
    ssid: bytes = args.ssid.encode()
    password: bytes = subprocess.check_output(
        [
            "sudo",
            "-n",
            "nmcli",
            "--show-secrets",
            "--escape",
            "no",
            "--get-values",
            "802-11-wireless-security.psk",
            "connection",
            "show",
            args.profile,
        ]
    ).removesuffix(b"\n")
    if not 1 <= len(ssid) <= 32 or not 8 <= len(password) <= 63 or b"\n" in password:
        raise SystemExit("Expected a valid SSID and WPA passphrase")

    key_path: Path = Path.home() / ".config" / "oasis" / f"telemetrix-{PORT}.key"
    key_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    key: bytes = (
        key_path.read_bytes()[4:] if key_path.exists() else secrets.token_bytes(32)
    )
    if len(key) != 32:
        raise SystemExit("Invalid pairing key")
    record: bytes = LAYOUT.pack(b"LAB1", address, key, ssid, password)
    tools: Path = (
        Path.home() / ".arduino15/packages/arduino/tools/avrdude/6.3.0-arduino17"
    )
    programmer: list[str] = [
        str(tools / "bin/avrdude"),
        "-C",
        str(tools / "etc/avrdude.conf"),
        "-p",
        "atmega4809",
        "-c",
        "xplainedmini_updi",
        "-Pusb",
        "-D",
    ]
    # Keep EEPROM contents out of the workspace and programmer logs
    with tempfile.TemporaryDirectory(dir="/dev/shm") as tmp:
        image: Path = Path(tmp) / "eeprom.bin"
        subprocess.run(
            programmer + [f"-Ueeprom:r:{image}:r"], check=True, capture_output=True
        )
        data: bytearray = bytearray(image.read_bytes())
        if len(data) != 256:
            raise SystemExit("Unexpected EEPROM size")
        original: bytearray = data[OFFSET : OFFSET + LAYOUT.size]
        if original != b"\xff" * LAYOUT.size and original[:4] != b"LAB1":
            raise SystemExit("EEPROM area is in use")
        data[OFFSET : OFFSET + LAYOUT.size] = record
        image.write_bytes(data)
        with tempfile.NamedTemporaryFile(dir=key_path.parent, delete=False) as output:
            output.write(address + key)
        Path(output.name).replace(key_path)
        subprocess.run(
            programmer + [f"-Ueeprom:w:{image}:r", f"-Ueeprom:v:{image}:r"],
            check=True,
            capture_output=True,
        )
    print(f"Verified lab Wi-Fi provisioning for {socket.inet_ntoa(address)}:{PORT}")


if __name__ == "__main__":
    main()
