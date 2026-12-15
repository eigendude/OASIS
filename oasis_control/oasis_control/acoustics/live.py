################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Best-effort live transport with no encoding or DDS calls on the producer."""

from __future__ import annotations

import errno
import json
import select
import socket
import struct
import subprocess
import sys
import time
from collections.abc import Callable

from oasis_control.acoustics import alsa
from oasis_drivers.audio import live_flac


# Capture time (ns), original first sample and source sequence (zero-based)
_HEADER: struct.Struct = struct.Struct("!QQQ")
_MAX_PACKET: int = _HEADER.size + alsa.FRAMES * alsa.WIDTH
# Keep at most 80 ms of live audio. Kernel socket buffers can be smaller
_DEPTH: int = 4
Sink = Callable[[int, int, int, bytes, int], None]


class Transport:
    """One nonblocking producer and one disposable, lower-priority child."""

    def __init__(self, session: str, topic: str) -> None:
        self.stats: dict[str, int] = {}
        self._submitted: int = 0
        self._dropped: int = 0
        self._tx: socket.socket
        self._rx: socket.socket
        self._tx, self._rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        # Some kernels budget only two packets. Leave space for the bounded
        # application queue and datagram bookkeeping on either endpoint
        for endpoint, option in (
            (self._rx, socket.SO_RCVBUF),
            (self._tx, socket.SO_SNDBUF),
        ):
            if (
                endpoint.getsockopt(socket.SOL_SOCKET, option)
                < 2 * _DEPTH * _MAX_PACKET
            ):
                endpoint.setsockopt(socket.SOL_SOCKET, option, 2 * _DEPTH * _MAX_PACKET)
        self._tx.setblocking(False)
        self._rx.setblocking(False)
        fd: int = self._rx.fileno()
        try:
            self._process: subprocess.Popen[bytes] = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "oasis_control.nodes.train_microphone",
                    "--live-fd",
                    str(fd),
                    session,
                    topic,
                ],
                pass_fds=(fd,),
                stdin=subprocess.PIPE,
            )
        except Exception:
            self._tx.close()
            self._rx.close()
            raise

    def __call__(self, stamp: int, first: int, data: bytes) -> None:
        """Evict stale live data. Never wait for a reader, encoder or lock."""
        if not data or len(data) > _MAX_PACKET - _HEADER.size or len(data) % alsa.WIDTH:
            raise ValueError("Invalid live audio block")
        sequence: int = self._submitted
        self._submitted += 1
        packet: bytes = _HEADER.pack(stamp, first, sequence) + data
        # Peek only at the sequence of the oldest datagram. If the worker
        # races this eviction it can take the oldest itself. In either case,
        # only complete datagrams are consumed and sequence gaps remain visible
        try:
            head: bytes = self._rx.recv(_HEADER.size, socket.MSG_PEEK)
            if sequence - _HEADER.unpack(head)[2] >= _DEPTH:
                self._rx.recv(_MAX_PACKET)
                self._dropped += 1
        except BlockingIOError:
            pass
        try:
            self._tx.send(packet)
        except OSError as exc:
            if exc.errno not in (errno.ENOBUFS, errno.EAGAIN, errno.EWOULDBLOCK):
                raise
            try:
                self._rx.recv(_MAX_PACKET)
                self._dropped += 1
            except BlockingIOError:
                pass
            try:
                self._tx.send(packet)
            except OSError as exc:
                if exc.errno not in (errno.ENOBUFS, errno.EAGAIN, errno.EWOULDBLOCK):
                    raise
                self._dropped += 1

    def finish(self) -> dict[str, int]:
        """Collect counters outside capture and bound shutdown of a stuck writer."""
        if self._tx.fileno() < 0:
            return self.stats
        try:
            assert self._process.stdin is not None
            self._process.stdin.close()
            try:
                self._process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=0.2)
            try:
                self.stats.update(json.loads(self._tx.recv(8192)))
            except BlockingIOError:
                self.stats["errors"] = 1
            self.stats["submitted_blocks"] = self._submitted
            self.stats["dropped_blocks"] = self._dropped
            self.stats["unprocessed_blocks"] = max(
                0,
                self._submitted - self._dropped - self.stats.get("consumed_blocks", 0),
            )
            return self.stats
        finally:
            self._tx.close()
            self._rx.close()


def worker(
    sock: socket.socket,
    pipe: int,
    flac_ready: Callable[[], bool],
    flac: Sink,
) -> None:
    """Receive complete datagrams while the recording pipe remains open."""
    stats: dict[str, int] = {
        "consumed_blocks": 0,
        "pcm_blocks": 0,
        "pcm_bytes": 0,
        "flac_blocks": 0,
        "flac_bytes": 0,
        "encoder_cpu_ns": 0,
        "encoder_elapsed_ns": 0,
        "worker_cpu_ns": 0,
        "errors": 0,
    }
    expected: int = 0
    skipped: int = 0
    started: int = time.process_time_ns()
    try:
        while True:
            ready: list[int] = select.select([pipe, sock.fileno()], [], [])[0]
            if pipe in ready:
                return
            try:
                packet: bytes = sock.recv(_MAX_PACKET)
            except BlockingIOError:
                continue
            stamp, first, sequence = _HEADER.unpack_from(packet)
            skipped += sequence - expected
            expected = sequence + 1
            stats["consumed_blocks"] += 1
            data: bytes = packet[_HEADER.size :]
            count: int = len(data) // alsa.WIDTH
            try:
                if flac_ready() and not select.select([pipe], [], [], 0)[0]:
                    cpu: int = time.thread_time_ns()
                    start: int = time.perf_counter_ns()
                    encoded: bytes = live_flac.encode(data)
                    stats["encoder_cpu_ns"] += time.thread_time_ns() - cpu
                    stats["encoder_elapsed_ns"] += time.perf_counter_ns() - start
                    flac(stamp, first, count, encoded, skipped)
                    stats["flac_blocks"] += 1
                    stats["flac_bytes"] += len(encoded)
            except Exception:
                stats["errors"] += 1
    finally:
        stats["worker_cpu_ns"] = time.process_time_ns() - started
        sock.send(json.dumps(stats).encode())
