################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import errno
import socket
import sys
from pathlib import Path

import pytest

from oasis_drivers.serial.serial_owner import claim_serial_port


@pytest.mark.skipif(sys.platform != "linux", reason="Linux abstract sockets")
def test_serial_owner_rejects_alias_until_release(tmp_path: Path) -> None:
    port: Path = tmp_path / "ttyACM0"
    alias: Path = tmp_path / "uno"
    alias.symlink_to(port)
    first: socket.socket | None = claim_serial_port(str(port))
    assert first is not None
    with first:
        with pytest.raises(OSError) as error:
            claim_serial_port(str(alias))
        assert error.value.errno == errno.EADDRINUSE
    second: socket.socket | None = claim_serial_port(str(alias))
    assert second is not None
    with second as owner:
        assert owner.family == socket.AF_UNIX
    assert not port.exists()
