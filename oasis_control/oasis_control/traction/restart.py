################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fail closed on loss of the sole Station conductor."""

import fcntl
import os
import stat
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path


@dataclass
class RestartGuard:
    """A clean exit can be recorded only after the last callback has stopped."""

    # True on a new installation, interrupted process or latched stop
    inhibited: bool
    # Set only after an explicit stop from the already idle state
    clean_exit: bool = False


@contextmanager
def conductor_lock(directory: Path) -> Iterator[RestartGuard]:
    """Consume the clean token durably before opening any traction endpoints.

    No disk activity is required on an E-stop. Every live process already
    looks like a latched stop to its successor. A crash cannot write a token.
    """
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    owner: os.stat_result = directory.lstat()
    if (
        not stat.S_ISDIR(owner.st_mode)
        or owner.st_uid != os.geteuid()
        or owner.st_mode & 0o077
    ):
        raise PermissionError("Station requires a private traction directory")
    flags: int = os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK
    fd: int = os.open(directory / "conductor", flags, 0o600)
    try:
        info: os.stat_result = os.fstat(fd)
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != os.geteuid()
            or info.st_nlink != 1
            or info.st_mode & 0o077
        ):
            raise PermissionError("Invalid conductor lock")
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        token: bytes = b"idle-unlatched-v1\n"
        guard: RestartGuard = RestartGuard(os.read(fd, len(token) + 1) != token)
        os.ftruncate(fd, 0)
        os.fsync(fd)
        parent: int = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)
        yield guard
        if guard.clean_exit:
            if os.pwrite(fd, token, 0) != len(token):
                raise OSError("Incomplete shutdown record")
            os.fsync(fd)
    finally:
        os.close(fd)
