################################################################################
#
#  Copyright (C) 2026-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Seed a retained Uno once at boot. Only Falcon permits a DTR reset."""

import ctypes
import fcntl
import os
import platform
import pwd
import subprocess
import termios
import time
import tty
from pathlib import Path
from typing import Any


UNIT: str = "oasis_drivers@bridge.service"
UNO: Path = Path(
    "/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00"
)
FALCON_UNIT: str = "oasis-falcon-uno.service"
FALCON: Path = Path(
    "/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_0353638323635150C1B2-if00"
)
ACM: Path = Path("/sys/bus/usb/drivers/cdc_acm")


def device(board: Path = UNO) -> Path:
    """Wait for udev, then verify the actual serial number and control interface."""
    subprocess.run(["udevadm", "wait", "--timeout=30", str(board)], check=True)
    port: Path = board.resolve(strict=True)
    interface: Path = (Path("/sys/class/tty") / port.name / "device").resolve(
        strict=True
    )
    if (
        not port.is_char_device()
        or not (interface / "driver").samefile(ACM)
        or (interface / "bInterfaceClass").read_text().strip() != "02"
        or (interface.parent / "idVendor").read_text().strip() != "2341"
        or (interface.parent / "idProduct").read_text().strip() != "0043"
        or (interface.parent / "serial").read_text().strip()
        != ("0353638323635150C1B2" if board == FALCON else "758303334383514071D1")
        or subprocess.run(["fuser", str(port)]).returncode != 1
    ):
        raise RuntimeError("unexpected or occupied Uno")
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


def store(fd: int) -> None:
    lib: ctypes.CDLL = ctypes.CDLL("libsystemd.so.0")
    if (
        lib.sd_pid_notify_with_fds(
            0, 0, b"FDSTORE=1\nFDNAME=uno", ctypes.byref(ctypes.c_int(fd)), 1
        )
        != 1
        or lib.sd_notify_barrier(0, ctypes.c_uint64(5_000_000)) != 1
    ):
        raise RuntimeError("descriptor transfer failed")


def boot() -> None:
    """Warm starts only consume the store. Never reopen after losing it."""
    host: str = platform.node()
    station: bool = host == "station"
    board: Path = UNO if station else FALCON
    unit: str = UNIT if station else FALCON_UNIT
    if (
        host not in ("station", "falcon")
        or os.environ.get("OASIS_UNO") != str(board)
        or not Path("/proc/self/cgroup").read_text().strip().endswith("/" + unit)
    ):
        raise RuntimeError("requires the installed Uno bridge")
    stored: bytes = subprocess.check_output(
        ["systemctl", "show", "--value", "-p", "NFileDescriptorStore", unit]
    )
    if stored.strip() == b"1":
        return
    state: bytes = subprocess.check_output(
        ["systemctl", "show", "--value", "-p", "SystemState"]
    )
    if stored.strip() != b"0" or state.strip() != b"starting":
        raise RuntimeError("missing retained Uno outside system startup")
    # Never cold-open into a partly switched Station. The descriptor cannot
    # cross a boot. Missing permission to inspect the journal must also fail.
    if station:
        pending: Path = Path("/home/ubuntu/.local/state/oasis/station-incomplete")
        try:
            pending.lstat()
        except FileNotFoundError:
            pass
        else:
            raise RuntimeError("interrupted Station outage requires recovery")
    Path("/run/oasis-uno-started").touch(exist_ok=False)
    if station:
        suppress_dtr()
    else:
        # Stock cdc_acm raises DTR on the first open. The Uno R3 reset
        # capacitor turns this into the one requested cold boot reset.
        device(board)

    # Use the same account as the bridge. Start inhibited after host loss
    user: pwd.struct_passwd = pwd.getpwnam("ubuntu")
    os.initgroups(user.pw_name, user.pw_gid)
    os.setgid(user.pw_gid)
    os.setuid(user.pw_uid)
    stop: Path = Path(user.pw_dir) / ".local/state/oasis/motor01/estop"
    if station and not stop.is_file():
        stop.touch(mode=0o600, exist_ok=False)

    fd: int = os.open(board, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, termios.TIOCEXCL)
    tty.setraw(fd)
    settings: list[Any] = termios.tcgetattr(fd)
    settings[4:6] = [termios.B115200] * 2
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    if not station:
        time.sleep(2)
    store(fd)
    print(f"{host} boot retained Uno at 115200, suppress DTR={station}")


if __name__ == "__main__":
    boot()
