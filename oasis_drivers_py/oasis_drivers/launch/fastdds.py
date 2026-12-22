################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Select LAN interfaces before Fast DDS snapshots its transports."""

import hashlib
import os
import re
import socket
import sys
import time
import xml.etree.ElementTree as ET
from ipaddress import IPv4Interface
from pathlib import Path
from tempfile import NamedTemporaryFile

import psutil
from ament_index_python import get_package_share_directory


PROFILE: str = "FASTDDS_DEFAULT_PROFILES_FILE"
LEGACY: str = "FASTRTPS_DEFAULT_PROFILES_FILE"
NS: str = "http://www.eprosima.com"


def profile_root() -> Path:
    """Return the private profile tree shared by launches under this account."""
    return Path.home() / ".local/state/oasis/fastdds"


def kinect_environment(share: Path) -> dict[str, str]:
    """Switch only a managed default to its matching large-frame profile."""
    if os.getenv(LEGACY):
        return {}
    current: Path = Path(os.getenv(PROFILE) or share / "fastdds.xml")
    if current != share / "fastdds.xml" and (
        current.name != "fastdds.xml" or current.parent.parent != profile_root()
    ):
        return {}
    return {PROFILE: str(current.with_name("fastdds-kinect.xml"))}


def physical(name: str) -> bool:
    """Match Ethernet and Wi-Fi hardware, excluding virtual links."""
    if sys.platform == "darwin":
        return re.fullmatch(r"en[0-9]+", name) is not None
    device: Path = Path("/sys/class/net") / name
    # ARPHRD_ETHER covers both Ethernet and Wi-Fi
    return (device / "device").exists() and (device / "type").read_text().strip() == "1"


def lan_interfaces() -> list[str]:
    """Return usable hardware links or the operator's explicit subset."""
    selection: str | None = os.getenv("OASIS_DDS_INTERFACES")
    up: set[str] = {name for name, stats in psutil.net_if_stats().items() if stats.isup}
    ready: list[str] = []
    for name, addresses in psutil.net_if_addrs().items():
        if name not in up:
            continue
        if selection is None:
            if not physical(name):
                continue
        elif name not in selection.split():
            continue
        for address in addresses:
            if address.family != socket.AF_INET or not address.netmask:
                continue
            ip: IPv4Interface = IPv4Interface((address.address, address.netmask))
            if (
                0 < ip.network.prefixlen < 32
                and not ip.is_loopback
                and not ip.is_link_local
                and not ip.is_unspecified
            ):
                ready.append(name)
                break
    return sorted(ready)


def render(template: Path, interfaces: list[str]) -> bytes:
    """Retain profile-specific tuning and replace only the UDP allowlist."""
    if not interfaces:
        raise ValueError("No DDS LAN interface")
    tree: ET.Element = ET.parse(template).getroot()
    allowed: ET.Element | None = tree.find(".//{*}interfaces/{*}allowlist")
    if allowed is None or tree.findtext(".//{*}useBuiltinTransports") != "false":
        raise ValueError(f"Missing restricted transport in {template}")
    allowed.clear()
    for name in ("127.0.0.1", *interfaces):
        ET.SubElement(allowed, f"{{{NS}}}interface", name=name, netmask_filter="ON")
    ET.register_namespace("", NS)
    ET.indent(tree)
    return ET.tostring(tree, encoding="utf-8", xml_declaration=True)


def profiles(share: Path, interfaces: list[str]) -> Path:
    """Publish a consistent pair for concurrent launches and later respawns."""
    files: dict[str, bytes] = {
        name: render(share / name, interfaces)
        for name in ("fastdds.xml", "fastdds-kinect.xml")
    }
    version: str = hashlib.sha256(b"".join(files.values())).hexdigest()
    directory: Path = profile_root() / version
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    for name, data in files.items():
        with NamedTemporaryFile(dir=directory, delete=False) as output:
            output.write(data)
        os.replace(output.name, directory / name)
    return directory / "fastdds.xml"


def configure() -> None:
    """Prepare the launch process and all its children before ROS init."""
    if os.getenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") != "rmw_fastrtps_cpp":
        return
    if os.getenv(LEGACY):
        return

    share: Path = Path(get_package_share_directory("oasis_drivers_py"))
    current: str | None = os.getenv(PROFILE)
    if current and Path(current) != share / "fastdds.xml":
        return
    # Wait up to two minutes for DHCP. Systemd retries on failure.
    timeout: int = 0 if os.getenv("OASIS_SKIP_NETWORK_READY_CHECK") == "1" else 120
    deadline: float = time.monotonic() + timeout
    interfaces: list[str]
    while not (interfaces := lan_interfaces()):
        if time.monotonic() >= deadline:
            raise RuntimeError("No active DDS LAN with an IPv4 subnet")
        print("Waiting for a DDS LAN interface", file=sys.stderr)
        time.sleep(5)
    os.environ[PROFILE] = str(profiles(share, interfaces))
    # Skip the additional DEFAULT_FASTDDS_PROFILES.xml search in the cwd
    os.environ["SKIP_DEFAULT_XML_FILE"] = "1"


if __name__ == "__main__":
    configure()
    if len(sys.argv) > 1:
        os.execvp(sys.argv[1], sys.argv[1:])
    print(os.getenv(PROFILE, ""))
