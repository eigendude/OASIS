################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One-time migration of the open Station Uno to the systemd fd store."""

import ctypes
import fcntl
import os
import platform
import struct
import subprocess
import termios
from pathlib import Path


UNIT: str = "oasis_drivers@bridge.service"
UNO: Path = Path(
    "/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00"
)


def borrow(board: Path, unit: str) -> tuple[int, int]:
    """Return a verified nonblocking descriptor and handle for the old owner."""
    if platform.machine() != "aarch64":
        raise RuntimeError("requires Linux arm64")
    pid: int = int(subprocess.check_output(["fuser", str(board)]))
    proc: Path = Path(f"/proc/{pid}")
    if not hasattr(os, "pidfd_open"):
        raise RuntimeError("pidfd support required")
    handle: int = os.pidfd_open(pid)
    if not (proc / "cgroup").read_text().strip().endswith("/" + unit):
        raise RuntimeError("unexpected serial owner")
    (target,) = (
        int(f.name)
        for f in (proc / "fd").iterdir()
        if f.resolve() == board.resolve(strict=True)
    )
    # Linux arm64 pidfd_getfd. No new tty open or DTR transition
    fd: int = ctypes.CDLL(None, use_errno=True).syscall(438, handle, target, 0)
    if fd < 0:
        raise OSError(ctypes.get_errno(), "cannot retain serial descriptor")
    if not os.path.samestat(os.fstat(fd), board.stat()) or os.get_blocking(fd):
        raise RuntimeError("wrong device or blocking serial fd")
    bits: int = struct.unpack("i", fcntl.ioctl(fd, termios.TIOCMGET, bytes(4)))[0]
    if (
        not bits & termios.TIOCM_DTR
        or termios.tcgetattr(fd)[4:6] != [termios.B115200] * 2
    ):
        raise RuntimeError("unexpected serial state")
    return fd, handle


def retain() -> None:
    """Duplicate the existing file description. Never open or configure a port."""
    if platform.node() != "station" or platform.machine() != "aarch64":
        raise RuntimeError("requires Station Linux arm64")
    fd, _ = borrow(UNO, UNIT)
    main: int = int(
        subprocess.check_output(["systemctl", "show", "--value", "-p", "MainPID", UNIT])
    )
    if not main or not (Path(f"/proc/{main}") / "cgroup").read_text().strip().endswith(
        "/" + UNIT
    ):
        raise RuntimeError("bridge launcher not found")
    os.environ["NOTIFY_SOCKET"] = "/run/systemd/notify"
    lib: ctypes.CDLL = ctypes.CDLL("libsystemd.so.0")
    if (
        lib.sd_pid_notify_with_fds(
            main, 0, b"FDSTORE=1\nFDNAME=uno", ctypes.byref(ctypes.c_int(fd)), 1
        )
        != 1
    ):
        raise RuntimeError("descriptor transfer failed")


if __name__ == "__main__":
    retain()
