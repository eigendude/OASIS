################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One-time ExecCondition for a live Falcon migration, run from /run."""

import os
import platform
import signal
import subprocess
import sys
import time
from pathlib import Path


# The installer puts this and the two imported modules in a root-only directory.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import boot
import retain


def adopt() -> None:
    if (
        platform.node() != "falcon"
        or os.environ.get("OASIS_UNO") != str(boot.FALCON)
        or not Path("/proc/self/cgroup")
        .read_text()
        .strip()
        .endswith("/" + boot.FALCON_UNIT)
    ):
        raise RuntimeError("requires the Falcon bridge")
    fd, handle = retain.borrow(boot.FALCON, "oasis_drivers.service")
    boot.store(fd)
    if (
        subprocess.check_output(
            [
                "systemctl",
                "show",
                "-p",
                "NFileDescriptorStore",
                "--value",
                boot.FALCON_UNIT,
            ]
        ).strip()
        != b"1"
    ):
        raise RuntimeError("descriptor migration failed")
    # Stop only the previous bridge child. The launcher's camera, IMU and
    # telemetry continue running. Never signal a reused process ID.
    # Linux-only signal API is absent from macOS typeshed.
    send_signal = getattr(signal, "pidfd_send_signal")
    send_signal(handle, signal.SIGINT)
    for _ in range(100):
        owners = subprocess.check_output(["fuser", str(boot.FALCON)]).split()
        if set(map(int, owners)) == {1, os.getpid()}:
            return
        time.sleep(0.1)
    raise RuntimeError("old writer did not release the Uno")


if __name__ == "__main__":
    adopt()
