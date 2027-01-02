# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Private Linux observation transport. No decoding, queuing or retries."""

import os
import socket
import struct
import sys


# Complete record bound in bytes, including all framing and optional evidence
MAX_RECORD: int = 65536
# Linux struct ucred contains native pid_t, uid_t, gid_t
_CREDENTIALS: struct.Struct = struct.Struct("iII")


def channel() -> tuple[socket.socket, socket.socket]:
    """Return reader and writer. Pass only the writer to the producer."""
    if sys.platform != "linux":
        raise NotImplementedError("Station requires Linux AF_UNIX credentials")
    reader: socket.socket
    writer: socket.socket
    reader, writer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        # SO_PEERCRED would report the creator of the inherited socketpair
        reader.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
        reader.setblocking(False)
        writer.setblocking(False)
        return reader, writer
    except BaseException:
        reader.close()
        writer.close()
        raise


def receive(reader: socket.socket, pid: int, uid: int, gid: int) -> bytes | None:
    """Take at most one record from the pinned producer.

    None means no data yet. Treat exceptions as withdrawal. Require the
    independent instance, sequence, losses, integrity and age checks at use.
    """
    if sys.platform != "linux":
        raise NotImplementedError("Station requires Linux AF_UNIX credentials")
    data: bytes
    ancillary: list[tuple[int, int, bytes]]
    flags: int
    try:
        data, ancillary, flags, _ = reader.recvmsg(
            MAX_RECORD,
            socket.CMSG_SPACE(_CREDENTIALS.size),
            socket.MSG_DONTWAIT | socket.MSG_CMSG_CLOEXEC,
        )
    except BlockingIOError:
        return None
    # Reject ancillary data other than credentials. Linux installs any
    # received descriptors even if the control buffer was too small.
    for level, kind, payload in ancillary:
        if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
            for (fd,) in struct.iter_unpack("i", payload):
                os.close(fd)
    if not data:
        raise EOFError("Empty observation or disconnected producer")
    if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
        raise ValueError("Truncated observation or credentials")
    if pid <= 0 or ancillary != [
        (socket.SOL_SOCKET, socket.SCM_CREDENTIALS, _CREDENTIALS.pack(pid, uid, gid))
    ]:
        raise PermissionError("Unexpected observation sender")
    return data
