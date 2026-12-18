################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Nonblocking native ALSA input for a stereo HDA internal microphone."""

from __future__ import annotations

import ctypes as ct
from array import array
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

from oasis_drivers.audio.alsa import CAPTURE
from oasis_drivers.audio.alsa import INTERLEAVED
from oasis_drivers.audio.alsa import NONBLOCK
from oasis_drivers.audio.alsa import blocks
from oasis_drivers.audio.alsa import check
from oasis_drivers.audio.live_flac import RATE


CARD_INTERFACE: int = 0
CHANNELS: int = 2


def right_channel(raw: bytes) -> bytes:
    """Preserve the right ADC samples exactly. The left has a large DC bias."""
    return array("h", raw)[1::CHANNELS].tobytes()


@contextmanager
def capture(card: str) -> Iterator[Iterator[tuple[int, bytes]]]:
    """Require the fixed analog input. Never fall back to a default device."""
    root: Path = Path("/proc/asound") / card
    if "id: ALC660-VD Analog" not in (root / "pcm0c/info").read_text().splitlines():
        raise ValueError("Unexpected internal microphone codec")
    lib: Any = ct.CDLL("libasound.so.2")
    pcm: ct.c_void_p = ct.c_void_p()
    ctl: ct.c_void_p = ct.c_void_p()
    jack: ct.c_void_p = ct.c_void_p()
    device: bytes = f"hw:CARD={card}".encode()
    check(lib.snd_ctl_open(ct.byref(ctl), device, NONBLOCK))
    try:
        check(lib.snd_ctl_elem_value_malloc(ct.byref(jack)))
        lib.snd_ctl_elem_value_set_interface(jack, CARD_INTERFACE)
        lib.snd_ctl_elem_value_set_name(jack, b"Mic Jack")
        _require_internal(lib, ctl, jack)
        check(lib.snd_pcm_open(ct.byref(pcm), device + b",DEV=0", CAPTURE, NONBLOCK))
        fmt: int = check(lib.snd_pcm_format_value(b"S16_LE"))
        # Allow 320 ms of headroom for scheduling stalls without resampling
        check(lib.snd_pcm_set_params(pcm, fmt, INTERLEAVED, CHANNELS, RATE, 0, 320000))
        params: str = (root / "pcm0c/sub0/hw_params").read_text()
        if not {"format: S16_LE", "channels: 2", "rate: 48000 (48000/1)"}.issubset(
            params.splitlines()
        ):
            raise ValueError(f"Unexpected ALSA negotiation {params}")
        check(lib.snd_pcm_start(pcm))
        yield _blocks(lib, pcm, ctl, jack)
    finally:
        if pcm.value:
            lib.snd_pcm_close(pcm)
        if jack.value:
            lib.snd_ctl_elem_value_free(jack)
        lib.snd_ctl_close(ctl)


def _require_internal(lib: Any, ctl: ct.c_void_p, jack: ct.c_void_p) -> None:
    check(lib.snd_ctl_elem_read(ctl, jack))
    if lib.snd_ctl_elem_value_get_boolean(jack, 0):
        raise ValueError("External mic jack connected")


def _blocks(
    lib: Any, pcm: ct.c_void_p, ctl: ct.c_void_p, jack: ct.c_void_p
) -> Iterator[tuple[int, bytes]]:
    """Yield first sample Unix ns and mono S16_LE, or empty data while waiting."""
    for stamp, _, data in blocks(lib, pcm, CHANNELS):
        if data:
            _require_internal(lib, ctl, jack)
        yield stamp, right_channel(data)
