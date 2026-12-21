################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Record a native local E-UR20 clip into a new session subdirectory."""

from __future__ import annotations

import argparse
import ctypes as ct
import json
import os
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from oasis_drivers.audio import usb_mic
from oasis_drivers.audio.alsa import blocks
from oasis_drivers.audio.drain import Drain
from oasis_drivers.audio.live_flac import RATE
from oasis_drivers.audio.live_flac import WIDTH


def record(
    session: Path, seconds: int, monitor: Callable[[int, bytes], bool] | None = None
) -> None:
    if seconds <= 0:
        raise ValueError("Expected a positive number of seconds")
    lib: Any = ct.CDLL("libasound.so.2")
    card: Path = usb_mic.discover()
    device: bytes = f"hw:{card.name[4:]}".encode()
    level: int = usb_mic.gain(lib, device)
    folder: Path = session / "microphone"
    folder.mkdir(parents=True)
    meta: dict[str, Any] = {
        "rate": RATE,
        "channels": 1,
        "format": "S16_LE",
        "gain_step": level,
        "usb_id": usb_mic.USB_ID,
        "frames": 0,
        "stream": (card / "stream0").read_text(),
    }
    info: Path = folder / "audio.json"
    info.write_text(json.dumps(meta))
    start: float = time.monotonic()
    check_at: float = start + 1
    try:
        with (folder / "audio.pcm").open("xb") as raw, (folder / "audio.jsonl").open(
            "x"
        ) as index:

            def persist(item: tuple[int, int, int, bytes]) -> None:
                stamp, span, first, data = item
                raw.write(data)
                index.write(
                    json.dumps(
                        {
                            "stamp_ns": stamp,
                            "query_ns": span,
                            "first": first,
                            "frames": len(data) // WIDTH,
                        }
                    )
                    + "\n"
                )

            # 512 native 20 ms blocks absorb ten seconds of storage delay.
            # Stop ALSA first, then drain both files before declaring closure
            last: float = time.monotonic()
            longest: float = 0
            with Drain(persist, 512) as queue, usb_mic.capture(lib, card) as pcm:
                meta["hw_params"] = (card / "pcm0c/sub0/hw_params").read_text()
                start = time.monotonic()
                for stamp, span, data in blocks(lib, pcm, 1):
                    now: float = time.monotonic()
                    if now >= check_at:
                        if usb_mic.gain(lib, device) != level:
                            raise ValueError("Microphone gain changed")
                        check_at = now + 1
                    if data:
                        frames: int = len(data) // WIDTH
                        longest = max(longest, now - last)
                        last = now
                        queue.offer((stamp, span, meta["frames"], data))
                        meta["frames"] += frames
                        if monitor and not monitor(stamp, data):
                            break
                    if now >= start + seconds:
                        break
                if not meta["frames"]:
                    raise ValueError("No native audio")
            for stream in (raw, index):
                stream.flush()
                os.fsync(stream.fileno())
            meta.update(
                blocks=queue.written, peak_blocks=queue.peak, max_service_s=longest
            )
        meta["closed_ns"] = time.time_ns()
    except BaseException as error:
        meta["error"] = repr(error)
        meta["overrun"] = isinstance(error, BrokenPipeError)
        raise
    finally:
        meta["elapsed_s"] = time.monotonic() - start
        info.write_text(json.dumps(meta, indent=2))


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--seconds", type=int, required=True)
    args: argparse.Namespace = parser.parse_args()
    record(args.session, args.seconds)
