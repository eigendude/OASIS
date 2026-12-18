################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
import socket
import sys


def claim_serial_port(port: str) -> socket.socket | None:
    """Reserve a Linux port across bridge processes without opening the tty."""
    if sys.platform != "linux":
        return None

    # Abstract addresses vanish with the last descriptor, even after a crash
    owner: socket.socket = socket.socket(socket.AF_UNIX)
    try:
        owner.bind(b"\0oasis.serial." + os.fsencode(os.path.realpath(port)))
    except OSError:
        owner.close()
        raise
    return owner
