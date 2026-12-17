################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Explicit built-in Mac input with first-sample timestamps, independent of ROS."""

from __future__ import annotations

import math
import time
from collections.abc import Iterator
from collections.abc import Mapping
from collections.abc import Sequence
from contextlib import contextmanager
from importlib import import_module
from queue import Empty
from queue import Full
from queue import Queue
from threading import Event
from typing import Any

from oasis_drivers.audio.live_flac import FRAMES
from oasis_drivers.audio.live_flac import RATE
from oasis_drivers.audio.live_flac import WIDTH


CARD: str = "CoreAudio:MacBook"
# Match a physical input by name and host API, never the current default
NAMES: tuple[str, ...] = (
    "MacBook Pro Microphone",
    "MacBook Air Microphone",
    "MacBook Microphone",
)
NS: int = 1_000_000_000
# Bound queued audio to 16 blocks of 20 ms before reporting an overrun
BACKLOG: int = 16


def device_index(
    devices: Sequence[Mapping[str, Any]], apis: Sequence[Mapping[str, Any]]
) -> int:
    matches: list[int] = [
        i
        for i, device in enumerate(devices)
        if device["name"] in NAMES
        and device["max_input_channels"] > 0
        and apis[device["hostapi"]]["name"] == "Core Audio"
    ]
    if len(matches) != 1:
        raise ValueError(
            f"Expected one built-in MacBook microphone, found {len(matches)}"
        )
    return matches[0]


@contextmanager
def capture() -> Iterator[Iterator[tuple[int, bytes]]]:
    """Yield Unix ns and mono S16_LE blocks. Fail on any discontinuity."""
    sd: Any = import_module("sounddevice")
    index: int = device_index(sd.query_devices(), sd.query_hostapis())
    pending: Queue[tuple[float, bytes]] = Queue(BACKLOG)
    lost: Event = Event()

    def receive(data: Any, frames: int, timing: Any, status: Any) -> None:
        adc: float = timing.inputBufferAdcTime
        if (
            status
            or frames != FRAMES
            or len(data) != frames * WIDTH
            or not math.isfinite(adc)
            or adc <= 0
        ):
            lost.set()
            raise sd.CallbackAbort
        try:
            pending.put_nowait((adc, bytes(data)))
        except Full:
            lost.set()
            raise sd.CallbackAbort from None

    def read(stream: Any, offset: int) -> Iterator[tuple[int, bytes]]:
        while not lost.is_set():
            try:
                adc, raw = pending.get(timeout=0.1)
            except Empty:
                if not stream.active:
                    break
                yield 0, b""
                continue
            yield offset + round(adc * NS), raw
        raise OSError("Core Audio input stopped or dropped samples")

    try:
        with sd.RawInputStream(
            device=index,
            samplerate=RATE,
            channels=1,
            dtype="int16",
            blocksize=FRAMES,
            callback=receive,
            dither_off=True,
        ) as stream:
            # Translate the ADC clock once. Callback scheduling never sets the
            # recording timeline or introduces per-block wall-clock jitter.
            before: int = time.time_ns()
            clock: float = stream.time
            offset: int = (before + time.time_ns()) // 2 - round(clock * NS)
            yield read(stream, offset)
    except sd.PortAudioError as exc:
        raise OSError(f"Core Audio input unavailable: {exc}") from exc
