# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise the Linux socket boundary with an inherited producer endpoint."""

import os
import socket
import struct
import subprocess
import sys
import unittest

from transport import MAX_RECORD
from transport import channel
from transport import receive


@unittest.skipUnless(sys.platform == "linux", "Needs Linux AF_UNIX credentials")
class TransportTest(unittest.TestCase):
    def setUp(self) -> None:
        self.rx: socket.socket
        self.tx: socket.socket
        self.rx, self.tx = channel()
        self.addCleanup(self.rx.close)
        self.addCleanup(self.tx.close)
        self.owner: tuple[int, int, int] = (os.getpid(), os.getuid(), os.getgid())

    def test_empty_full_overflow_and_disconnect(self) -> None:
        self.assertIsNone(receive(self.rx, *self.owner))
        data: bytes = bytes(MAX_RECORD)
        self.tx.send(data)
        self.assertEqual(receive(self.rx, *self.owner), data)
        self.tx.send(data + b"x")
        with self.assertRaises(ValueError):
            receive(self.rx, *self.owner)
        self.tx.close()
        with self.assertRaises(EOFError):
            receive(self.rx, *self.owner)

    def test_wrong_sender(self) -> None:
        for index in range(3):
            wrong: list[int] = list(self.owner)
            wrong[index] += 1
            self.tx.send(b"test")
            with self.assertRaises(PermissionError):
                receive(self.rx, *wrong)

    def test_no_credentials_or_injected_fds(self) -> None:
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 0)
        self.tx.send(b"test")
        with self.assertRaises(PermissionError):
            receive(self.rx, *self.owner)
        for enabled in (0, 1):
            self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, enabled)
            before: set[str] = set(os.listdir("/proc/self/fd"))
            self.tx.sendmsg(
                [b"test"],
                [
                    (
                        socket.SOL_SOCKET,
                        socket.SCM_RIGHTS,
                        struct.pack("i", self.tx.fileno()),
                    )
                ],
            )
            with self.assertRaises((PermissionError, ValueError)):
                receive(self.rx, *self.owner)
            self.assertEqual(set(os.listdir("/proc/self/fd")), before)

    @unittest.skipUnless(os.getenv("TRANSPORT_TEST"), "Needs C++ test executable")
    def test_inherited_sender(self) -> None:
        fd: int = self.tx.fileno()
        with subprocess.Popen(
            [os.environ["TRANSPORT_TEST"], str(fd)], pass_fds=(fd,)
        ) as child:
            self.tx.close()
            self.assertEqual(child.wait(timeout=3), 0)
            identity: tuple[int, int, int] = (child.pid, os.getuid(), os.getgid())
            self.assertEqual(receive(self.rx, *identity), b"head" + bytes(512) + b"{}")
            self.assertEqual(
                receive(self.rx, *identity), b"h" + b"a" * (MAX_RECORD - 1)
            )
            with self.assertRaises(EOFError):
                receive(self.rx, *identity)
