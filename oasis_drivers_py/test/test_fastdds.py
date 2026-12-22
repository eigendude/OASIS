################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import os
import socket
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from oasis_drivers.launch import fastdds


CONFIG: Path = Path(__file__).parents[1] / "config"


def test_interface_inventory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Exercise Linux device backing, address readiness and exact overrides."""
    names: list[str] = [
        "eth0",
        "wlan0",
        "down",
        "waiting",
        "linklocal",
        "tun0",
        "wg0",
        "docker0",
        "veth1",
        "vmnet1",
        "tap0",
        "enp3s0",
    ]
    stats: dict[str, SimpleNamespace] = {
        name: SimpleNamespace(isup=name != "down") for name in names
    }
    addresses: dict[str, list[SimpleNamespace]] = {
        name: [
            SimpleNamespace(
                family=socket.AF_INET,
                address="169.254.1.3" if name == "linklocal" else f"192.0.2.{index}",
                netmask="255.255.255.0",
            )
        ]
        for index, name in enumerate(names, 1)
    }
    addresses["waiting"] = []
    # A virtual link with a plausible Ethernet name has no backing device
    for name in names[:5]:
        (tmp_path / name / "device").mkdir(parents=True)
        (tmp_path / name / "type").write_text("1")
    monkeypatch.delenv("OASIS_DDS_INTERFACES", raising=False)
    monkeypatch.setattr("sys.platform", "linux")
    with (
        patch.object(fastdds, "Path", return_value=tmp_path),
        patch("psutil.net_if_stats", return_value=stats),
        patch("psutil.net_if_addrs", return_value=addresses),
    ):
        assert fastdds.lan_interfaces() == ["eth0", "wlan0"]
        addresses["eth0"][0].address = "192.0.2.200"
        monkeypatch.setenv("OASIS_DDS_INTERFACES", "eth0 absent")
        assert fastdds.lan_interfaces() == ["eth0"]
        monkeypatch.setenv("OASIS_DDS_INTERFACES", "absent")
        assert fastdds.lan_interfaces() == []
    monkeypatch.setattr("sys.platform", "darwin")
    assert fastdds.physical("en0") and fastdds.physical("en12")
    assert not any(fastdds.physical(name) for name in ("utun0", "bridge100", "awdl0"))


@pytest.mark.parametrize("platform", ["linux", "darwin"])
def test_transport_pair(platform: str, tmp_path: Path) -> None:
    share: Path = tmp_path / "share"
    share.mkdir()
    base: Path = CONFIG / "macos" if platform == "darwin" else CONFIG
    for name, source in (("fastdds.xml", base), ("fastdds-kinect.xml", CONFIG)):
        (share / name).write_bytes((source / name).read_bytes())
    with (
        patch.dict(os.environ, {"HOME": str(tmp_path)}, clear=True),
        patch.object(fastdds, "get_package_share_directory", return_value=str(share)),
        patch.object(fastdds, "lan_interfaces", side_effect=[[], ["lan0", "wifi0"]]),
        patch("time.sleep") as sleep,
    ):
        fastdds.configure()
        sleep.assert_called_once()
        default: Path = Path(os.environ[fastdds.PROFILE])
        kinect: Path = Path(fastdds.kinect_environment(share)[fastdds.PROFILE])
        assert kinect == default.with_name("fastdds-kinect.xml")
        assert os.environ["SKIP_DEFAULT_XML_FILE"] == "1"
        for path in (default, kinect):
            tree: ET.Element = ET.parse(path).getroot()
            assert tree.findtext(".//{*}useBuiltinTransports") == "false"
            assert tree.findtext(".//{*}property/{*}value") == "registration_only"
            assert [e.text for e in tree.findall(".//{*}type")] == ["SHM", "UDPv4"]
            assert [e.attrib for e in tree.findall(".//{*}allowlist/{*}interface")] == [
                {"name": name, "netmask_filter": "ON"}
                for name in ("127.0.0.1", "lan0", "wifi0")
            ]
            if path == kinect or platform == "darwin":
                assert tree.findtext(".//{*}segment_size") == "33554432"
            if path == kinect:
                assert tree.findtext(".//{*}sendBufferSize") == "16777216"
                assert tree.findtext(".//{*}sendSocketBufferSize") == "16777216"
            elif platform == "darwin":
                assert tree.findtext(".//{*}sendBufferSize") == "4194304"
                assert tree.findtext(".//{*}non_blocking_send") == "true"


@pytest.mark.parametrize("key", [fastdds.PROFILE, fastdds.LEGACY])
def test_operator_profile(key: str) -> None:
    with (
        patch.dict(os.environ, {key: "/custom.xml"}, clear=True),
        patch.object(fastdds, "get_package_share_directory", return_value=str(CONFIG)),
    ):
        fastdds.configure()
        assert dict(os.environ) == {key: "/custom.xml"}
        assert fastdds.kinect_environment(CONFIG) == {}


def test_fail_closed(tmp_path: Path) -> None:
    with (
        patch.dict(os.environ, {"OASIS_SKIP_NETWORK_READY_CHECK": "1"}, clear=True),
        patch.object(
            fastdds, "get_package_share_directory", return_value=str(tmp_path)
        ),
        patch.object(fastdds, "lan_interfaces", return_value=[]),
    ):
        with pytest.raises(RuntimeError, match="No active DDS LAN"):
            fastdds.configure()
        assert fastdds.PROFILE not in os.environ
    with pytest.raises(ValueError):
        fastdds.render(CONFIG / "fastdds.xml", [])
    old: Path = tmp_path / "old.xml"
    old.write_text("<profiles/>")
    with pytest.raises(ValueError):
        fastdds.render(old, ["lan"])
