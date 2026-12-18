################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Native signed 16-bit PCM packets timed at the hardware queue."""

from __future__ import annotations

import ctypes as ct
import errno
import time
from collections.abc import Iterator
from typing import Any

from oasis_drivers.audio.live_flac import FRAMES
from oasis_drivers.audio.live_flac import RATE
from oasis_drivers.audio.live_flac import WIDTH


NS: int = 1_000_000_000
CAPTURE: int = 1
NONBLOCK: int = 1
INTERLEAVED: int = 3


def check(result: int) -> int:
    if result < 0:
        raise OSError(-result, f"ALSA error {result}")
    return result


def blocks(
    lib: Any, pcm: ct.c_void_p, channels: int
) -> Iterator[tuple[int, int, bytes]]:
    """Wait for complete blocks and retain even a short hardware read."""
    frame_bytes: int = channels * WIDTH
    data: ct.Array[ct.c_char] = ct.create_string_buffer(FRAMES * frame_bytes)
    queued: ct.c_long = ct.c_long()
    delay: ct.c_long = ct.c_long()
    while True:
        available: int = check(lib.snd_pcm_avail(pcm))
        if available < FRAMES:
            time.sleep((FRAMES - available) / RATE)
            yield 0, 0, b""
            continue
        size: int = lib.snd_pcm_readi(pcm, data, ct.c_ulong(FRAMES))
        if size in (0, -errno.EAGAIN):
            yield 0, 0, b""
            continue
        check(size)
        # Match Station's midpoint estimate, subtracting unread and read frames
        before: int = time.time_ns()
        check(lib.snd_pcm_avail_delay(pcm, ct.byref(queued), ct.byref(delay)))
        after: int = time.time_ns()
        stamp: int = (before + after) // 2 - round((size + delay.value) * NS / RATE)
        yield stamp, after - before, data.raw[: size * frame_bytes]
