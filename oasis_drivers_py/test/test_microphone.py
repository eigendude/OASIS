################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Verify capture, FLAC recovery and queue boundaries without live hardware."""

from __future__ import annotations

import ctypes.util
import os
from collections.abc import Iterator
from queue import Queue
from unittest.mock import Mock

import pytest

from oasis_drivers.audio.internal_mic import right_channel
from oasis_drivers.audio.live_flac import decode
from oasis_drivers.audio.live_flac import encode
from oasis_drivers.audio.stream import Block
from oasis_drivers.audio.stream import pump
from oasis_drivers.hardware.hosts import get_host_hardware_config


def test_disabled_microphones_and_channel() -> None:
    assert get_host_hardware_config("bar", "bar").microphone_card is None
    assert get_host_hardware_config("station", "station").microphone_card is None
    assert right_channel(bytes.fromhex("1234ffff abcd0080")) == bytes.fromhex(
        "ffff0080"
    )


def test_full_queue_preserves_sample_indices_and_reconnect() -> None:
    pending: Queue[Block] = Queue(1)
    wake: Mock = Mock()

    def blocks() -> Iterator[tuple[int, bytes]]:
        yield 0, b""
        yield 100, bytes(1920)
        yield 200, bytes(1920)
        first: Block = pending.get_nowait()
        assert first.first == first.drops == 0
        yield 300, bytes(1920)

    pump(blocks(), lambda: True, pending, wake)
    last: Block = pending.get_nowait()
    assert wake.call_count == 2
    assert (last.stamp, last.first, last.drops) == (300, 1920, 1)
    pump([(400, bytes(1920))], lambda: False, pending, wake)
    assert pending.empty()
    pump([(500, bytes(1920))], lambda: True, pending, wake)
    new: Block = pending.get_nowait()
    assert new.session != last.session
    assert new.first == new.drops == 0


@pytest.mark.skipif(not ctypes.util.find_library("FLAC"), reason="Requires libFLAC")
def test_independent_lossless_packets() -> None:
    original: bytes = os.urandom(1920)
    packet: bytes = encode(original)
    assert len(packet) <= 4096
    with pytest.raises(ValueError):
        decode(packet[:-2], 960)
    with pytest.raises(ValueError):
        decode(packet, 959)
    assert decode(packet, 960) == original
    assert decode(encode(bytes(1920)), 960) == bytes(1920)
