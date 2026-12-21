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
import re
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

from oasis_drivers.audio.alsa import CAPTURE
from oasis_drivers.audio.alsa import INTERLEAVED
from oasis_drivers.audio.alsa import NONBLOCK
from oasis_drivers.audio.alsa import check
from oasis_drivers.audio.live_flac import RATE


USB_ID: str = "046d:0a03"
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
        # Keep native 40 ms periods while a descheduled recorder can fall
        # behind by over a second at Station. Blocks still drain immediately
        # and use the hardware backlog to timestamp the oldest sample.
        fmt: int = check(lib.snd_pcm_format_value(b"S16_LE"))
        hw = ct.c_void_p()
        check(lib.snd_pcm_hw_params_malloc(ct.byref(hw)))
        try:
            check(lib.snd_pcm_hw_params_any(pcm, hw))
            check(lib.snd_pcm_hw_params_set_access(pcm, hw, INTERLEAVED))
            check(lib.snd_pcm_hw_params_set_format(pcm, hw, fmt))
            check(lib.snd_pcm_hw_params_set_channels(pcm, hw, 1))
            check(lib.snd_pcm_hw_params_set_rate(pcm, hw, RATE, 0))
            period = RATE // 25
            check(lib.snd_pcm_hw_params_set_period_size(pcm, hw, ct.c_ulong(period), 0))
            check(
                lib.snd_pcm_hw_params_set_buffer_size(pcm, hw, ct.c_ulong(48 * period))
            )
            check(lib.snd_pcm_hw_params(pcm, hw))
        finally:
            lib.snd_pcm_hw_params_free(hw)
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
