################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check the live transport independently of ALSA and ROS discovery."""

from __future__ import annotations

import ctypes.util
import os
import socket
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_control.acoustics import live
from oasis_drivers.audio import live_flac


@pytest.mark.skipif(not ctypes.util.find_library("FLAC"), reason="Optional libFLAC")
def test_join_loss_and_independent_decode() -> None:
    originals: list[bytes] = [
        os.urandom(1920),
        bytes(1920),
        os.urandom(1920),
        b"\x00\x80\xff\x7f" * 480,
        os.urandom(96),
    ]
    encoded: list[bytes] = [live_flac.encode(x) for x in originals]
    # Join in the middle, drop one block, recover immediately, replay reordered
    for i in (1, 3, 4, 0, 2):
        assert live_flac.decode(encoded[i], len(originals[i]) // 2) == originals[i]
    for bad in (encoded[0][:-2], encoded[1][8:], encoded[2][:100], bytes(4097)):
        with pytest.raises(ValueError):
            live_flac.decode(bad, 960)
    with pytest.raises(ValueError):
        live_flac.decode(encoded[0], 959)
    for block in (b"", b"\0", bytes(1922)):
        with pytest.raises(ValueError):
            live_flac.encode(block)


@contextmanager
def local_worker(compressed: Mock, flac: live.Sink) -> Iterator[live.Transport]:
    """Stand in for the child ROS process with actual datagrams and pipe EOF."""
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, "rb") as pipe, os.fdopen(write_fd, "wb") as gate:
        process: Mock = Mock(stdin=gate)
        with patch.object(live.subprocess, "Popen", return_value=process):
            sender: live.Transport = live.Transport("session", "/test")
        with socket.socket(fileno=os.dup(sender._rx.fileno())) as duplicate:
            task: threading.Thread = threading.Thread(
                target=live.worker,
                args=(duplicate, pipe.fileno(), compressed, flac),
            )
            process.wait.side_effect = task.join
            task.start()
            try:
                yield sender
            finally:
                sender.finish()
                assert not task.is_alive()


def test_subscribers_gate_each_block() -> None:
    compressed: Mock = Mock(side_effect=[False, False, True])
    done: threading.Event = threading.Event()
    flac: Mock = Mock(side_effect=lambda *a: done.set())
    with patch.object(live_flac, "encode", return_value=b"flac") as encoder:
        with local_worker(compressed, flac) as sender:
            for i in range(3):
                sender(i + 1, i * 960, bytes([i]) * 1920)
            assert done.wait(1)
        encoder.assert_called_once_with(b"\x02" * 1920)
    flac.assert_called_once_with(3, 1920, 960, b"flac", 0)
    assert sender.stats["pcm_bytes"] == 0
    assert sender.stats["flac_blocks"] == 1
    assert sender.stats["errors"] == 0
    assert sender.stats["encoder_elapsed_ns"] > 0


def test_stalled_writer_discards_oldest_only() -> None:
    blocked: threading.Event = threading.Event()
    resume: threading.Event = threading.Event()
    done: threading.Event = threading.Event()
    seen: list[tuple[int, int]] = []

    def write(stamp: int, first: int, count: int, data: bytes, dropped: int) -> None:
        seen.append((first, dropped))
        if first == 0:
            blocked.set()
            resume.wait(2)
        if first == 12 * 960:
            done.set()

    with patch.object(live_flac, "encode", return_value=b"flac"):
        with local_worker(Mock(return_value=True), write) as sender:
            sender(1, 0, bytes(1920))
            assert blocked.wait(1)
            for i in range(1, 13):
                sender(i + 1, i * 960, bytes(1920))
            assert seen == [(0, 0)]
            resume.set()
            assert done.wait(1)
    assert seen == [(0, 0)] + [(i * 960, 8) for i in range(9, 13)]
    assert sender.stats["dropped_blocks"] == 8
    assert sender.stats["consumed_blocks"] == 5
    assert sender.stats["unprocessed_blocks"] == 0


def test_encoder_failure_does_not_disable_next_block() -> None:
    done: threading.Event = threading.Event()
    flac: Mock = Mock(side_effect=lambda *a: done.set())
    with patch.object(live_flac, "encode", side_effect=[ValueError("failed"), b"ok"]):
        with local_worker(Mock(return_value=True), flac) as sender:
            sender(1, 0, bytes(1920))
            sender(2, 960, bytes(1920))
            assert done.wait(1)
    assert sender.stats["errors"] == 1
    assert sender.stats["flac_blocks"] == 1
