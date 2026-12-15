################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Native Linux USB microphone discovery and capture without a sound server."""

from __future__ import annotations

import ctypes as ct
import errno
import re
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any


USB_ID: str = "046d:0a03"
RATE: int = 48000
# Twenty milliseconds per packet, one signed 16-bit mono sample per frame
FRAMES: int = RATE // 50
WIDTH: int = 2
NS: int = 1_000_000_000
# ALSA pcm.h and control.h enum values
CAPTURE: int = 1
NONBLOCK: int = 1
INTERLEAVED: int = 3
MIXER: int = 2


def discover(root: Path = Path("/proc/asound")) -> Path:
    cards: list[Path] = [
        p.parent
        for p in root.glob("card[0-9]*/usbid")
        if p.read_text().strip().lower() == USB_ID
    ]
    if len(cards) != 1:
        raise ValueError(f"Expected one E-UR20 ({USB_ID}), found {len(cards)}")
    card: Path = cards[0]
    stream: str = (card / "stream0").read_text()
    modes: list[str] = stream.partition("Capture:")[2].split("Altset ")
    if not any(
        re.search(r"Format:\s+S16_LE\b", mode)
        and re.search(r"Channels:\s+1\b", mode)
        and re.search(r"Rates:.*\b48000\b", mode)
        for mode in modes[1:]
    ):
        raise ValueError("No native 48 kHz signed 16-bit mono capture mode")
    controls: set[str] = set(
        re.findall('Control: name="([^"]+)"', (card / "usbmixer").read_text())
    )
    if controls != {"Mic Capture Volume", "Mic Capture Switch"}:
        raise ValueError(f"Unverified mixer controls {controls}")
    return card


def check(result: int) -> int:
    if result < 0:
        raise OSError(-result, f"ALSA error {result}")
    return result


def gain(lib: Any, device: bytes) -> int:
    """Read the physical fixed gain step. Never override a privacy mute."""
    ctl: ct.c_void_p = ct.c_void_p()
    value: ct.c_void_p = ct.c_void_p()
    check(lib.snd_ctl_open(ct.byref(ctl), device, NONBLOCK))
    try:
        check(lib.snd_ctl_elem_value_malloc(ct.byref(value)))
        lib.snd_ctl_elem_value_set_interface(value, MIXER)
        lib.snd_ctl_elem_value_set_name(value, b"Mic Capture Switch")
        check(lib.snd_ctl_elem_read(ctl, value))
        if not lib.snd_ctl_elem_value_get_boolean(value, 0):
            raise ValueError("Microphone muted")
        # Reading the switch populates numid, which takes priority over name
        lib.snd_ctl_elem_value_set_numid(value, 0)
        lib.snd_ctl_elem_value_set_name(value, b"Mic Capture Volume")
        check(lib.snd_ctl_elem_read(ctl, value))
        return int(lib.snd_ctl_elem_value_get_integer(value, 0))
    finally:
        if value.value:
            lib.snd_ctl_elem_value_free(value)
        lib.snd_ctl_close(ctl)


@contextmanager
def capture(lib: Any, card: Path) -> Iterator[ct.c_void_p]:
    pcm: ct.c_void_p = ct.c_void_p()
    device: bytes = f"hw:{card.name[4:]},0".encode()
    check(lib.snd_pcm_open(ct.byref(pcm), device, CAPTURE, NONBLOCK))
    try:
        if (card / "usbid").read_text().strip().lower() != USB_ID:
            raise ValueError("USB identity changed")
        # No software rate conversion. Allow 160 ms of hardware buffering
        fmt: int = check(lib.snd_pcm_format_value(b"S16_LE"))
        check(lib.snd_pcm_set_params(pcm, fmt, INTERLEAVED, 1, RATE, 0, 160000))
        params: str = (card / "pcm0c/sub0/hw_params").read_text()
        if not all(
            field in params.splitlines()
            for field in ("format: S16_LE", "channels: 1", "rate: 48000 (48000/1)")
        ):
            raise ValueError(f"Unexpected ALSA negotiation {params}")
        check(lib.snd_pcm_start(pcm))
        yield pcm
    finally:
        lib.snd_pcm_close(pcm)


def read(lib: Any, pcm: ct.c_void_p) -> tuple[int, int, bytes] | None:
    """Estimate first sample Unix ns from the post-read capture queue depth."""
    # Nonblocking ALSA can return a single millisecond of USB samples.
    # Wait for a complete packet to avoid publishing hundreds of tiny messages
    # per second. Check authorization again before the next read.
    available: int = check(lib.snd_pcm_avail(pcm))
    if available < FRAMES:
        time.sleep((FRAMES - available) / RATE)
        return None
    data: ct.Array[ct.c_char] = ct.create_string_buffer(FRAMES * WIDTH)
    size: int = lib.snd_pcm_readi(pcm, data, ct.c_ulong(FRAMES))
    if size in (0, -errno.EAGAIN):
        check(lib.snd_pcm_wait(pcm, 25))
        return None
    check(size)
    queued: ct.c_long = ct.c_long()
    delay: ct.c_long = ct.c_long()
    before: int = time.time_ns()
    check(lib.snd_pcm_avail_delay(pcm, ct.byref(queued), ct.byref(delay)))
    after: int = time.time_ns()
    # Midpoint brackets the driver query. Delay includes unread frames
    stamp: int = (before + after) // 2 - round((size + delay.value) * NS / RATE)
    return stamp, after - before, data.raw[: size * WIDTH]
