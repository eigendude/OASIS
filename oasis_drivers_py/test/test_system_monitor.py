################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from types import SimpleNamespace
from unittest.mock import Mock
from unittest.mock import call

import psutil
import pytest

from oasis_drivers.system.system_monitor import SystemMonitor
from oasis_drivers.system.system_types import DiskPartition


@pytest.mark.parametrize("failure", [PermissionError(), FileNotFoundError()])
def test_disk_usage_continues_after_inaccessible_mount(
    monkeypatch: pytest.MonkeyPatch, failure: OSError
) -> None:
    mounts: list[SimpleNamespace] = [
        SimpleNamespace(device=device, mountpoint=path, fstype="apfs", opts="rw")
        for device, path in [
            ("disk1", "/"),
            ("disk2", "/temporary"),
            ("disk3", "/data"),
        ]
    ]
    usage: Mock = Mock(
        side_effect=[
            SimpleNamespace(total=100, used=40, free=60, percent=40.0),
            failure,
            SimpleNamespace(total=200, used=30, free=170, percent=15.0),
        ]
    )
    monkeypatch.setattr(psutil, "disk_partitions", lambda: mounts)
    monkeypatch.setattr(psutil, "disk_usage", usage)

    assert SystemMonitor._get_disk_partitions() == [
        DiskPartition("disk1", "apfs", "/", "rw", 100, 40, 60, 40.0),
        DiskPartition("disk3", "apfs", "/data", "rw", 200, 30, 170, 15.0),
    ]
    assert usage.call_args_list == [call("/"), call("/temporary"), call("/data")]
