################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Seed the Station bridge's fd store once during system startup, without DTR."""

import ctypes
import fcntl
import os
import platform
import pwd
import subprocess
import termios
import tty
from pathlib import Path
from typing import Any


UNIT: str = "oasis_drivers@bridge.service"
UNO: Path = Path(
    "/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00"
)
ACM: Path = Path("/sys/bus/usb/drivers/cdc_acm")


def device() -> Path:
    """Wait for udev, then verify the actual serial number and control interface."""
    subprocess.run(["udevadm", "wait", "--timeout=30", str(UNO)], check=True)
    port: Path = UNO.resolve(strict=True)
    interface: Path = (Path("/sys/class/tty") / port.name / "device").resolve(
        strict=True
    )
    if (
        not port.is_char_device()
        or not (interface / "driver").samefile(ACM)
        or (interface / "bInterfaceClass").read_text().strip() != "02"
        or (interface.parent / "idVendor").read_text().strip() != "2341"
        or (interface.parent / "idProduct").read_text().strip() != "0043"
        or (interface.parent / "serial").read_text().strip() != "758303334383514071D1"
        or subprocess.run(["fuser", str(port)]).returncode != 1
    ):
        raise RuntimeError("unexpected or occupied Station Uno")
    return interface


def suppress_dtr() -> None:
    """Reprobe just the idle Uno with Linux's control-line suppression quirk."""
    interface: Path = device()
    # Linux 6.8 checks dynamic USB IDs first. 20df:0001 supplies exactly
    # QUIRK_CONTROL_LINE_STATE. Recheck on a driver change before any open
    if (
        not platform.release().startswith("6.8.")
        or (ACM / "module/srcversion").read_text().strip() != "BD9A02C3E1445C3C6D82783"
        or (ACM / "new_id").read_text().strip()
    ):
        raise RuntimeError("unverified cdc_acm driver or existing dynamic IDs")
    # Limit the temporary match to the communications interface. Remove
    # it immediately after binding. The bound instance keeps the quirk
    (ACM / "new_id").write_text("2341 0043 02 20df 0001")
    try:
        (ACM / "unbind").write_text(interface.name)
        subprocess.run(
            ["udevadm", "wait", "--removed", "--timeout=10", str(UNO)], check=True
        )
        (ACM / "bind").write_text(interface.name)
        if device() != interface:
            raise RuntimeError("Uno changed during bind")
    finally:
        (ACM / "remove_id").write_text("2341 0043")


def boot() -> None:
    """Warm starts only consume the store. Never reopen after losing it."""
    if (
        platform.node() != "station"
        or os.environ.get("OASIS_UNO") != str(UNO)
        or not Path("/proc/self/cgroup").read_text().strip().endswith("/" + UNIT)
    ):
        raise RuntimeError("requires the installed Station bridge")
    stored: bytes = subprocess.check_output(
        ["systemctl", "show", "--value", "-p", "NFileDescriptorStore", UNIT]
    )
    if stored.strip() == b"1":
        return
    state: bytes = subprocess.check_output(
        ["systemctl", "show", "--value", "-p", "SystemState"]
    )
    if stored.strip() != b"0" or state.strip() != b"starting":
        raise RuntimeError("missing retained Uno outside system startup")
    Path("/run/oasis-uno-started").touch(exist_ok=False)
    suppress_dtr()

    # Use the same account as the bridge. Start inhibited after host loss
    user: pwd.struct_passwd = pwd.getpwnam("ubuntu")
    os.initgroups(user.pw_name, user.pw_gid)
    os.setgid(user.pw_gid)
    os.setuid(user.pw_uid)
    stop: Path = Path(user.pw_dir) / ".local/state/oasis/motor01/estop"
    if not stop.is_file():
        stop.touch(mode=0o600, exist_ok=False)

    fd: int = os.open(UNO, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, termios.TIOCEXCL)
    tty.setraw(fd)
    settings: list[Any] = termios.tcgetattr(fd)
    settings[4:6] = [termios.B115200] * 2
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    lib: ctypes.CDLL = ctypes.CDLL("libsystemd.so.0")
    if (
        lib.sd_pid_notify_with_fds(
            0, 0, b"FDSTORE=1\nFDNAME=uno", ctypes.byref(ctypes.c_int(fd)), 1
        )
        != 1
        or lib.sd_notify_barrier(0, ctypes.c_uint64(5_000_000)) != 1
    ):
        raise RuntimeError("descriptor transfer failed")
    print("Station boot: retained Uno at 115200 with control lines suppressed")


if __name__ == "__main__":
    boot()
