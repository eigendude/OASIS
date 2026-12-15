################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Lossless indexed PCM, independent of ROS delivery and the telemetry bag."""

from __future__ import annotations

import ctypes as ct
import json
import shutil
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from oasis_control.acoustics import alsa
from oasis_control.acoustics.live import Transport


# Keep headroom for mandatory experiment data if storage gets low
RESERVE_BYTES: int = 2 * 1024**3
Publish = Callable[[int, int, bytes], None]


def counters(card: Path) -> dict[str, int]:
    usb: Path = Path("/sys/class/sound") / card.name / "device/../urbnum"
    paths: list[Path] = [usb, *Path("/sys/class/net").glob("*/statistics/?x_bytes")]
    result: dict[str, int] = {}
    for path in paths:
        try:
            result[str(path)] = int(path.read_text())
        except OSError:
            continue
    return result


def record(
    directory: Path, active: Callable[[], bool], publish: Publish | None
) -> None:
    """Write native samples first. A failed publisher can only disable itself."""
    lib: Any = ct.CDLL("libasound.so.2")
    card: Path = alsa.discover()
    device: bytes = f"hw:{card.name[4:]}".encode()
    level: int = alsa.gain(lib, device)
    if level != 8:
        raise ValueError(f"Expected fixed E-UR20 gain step 8, got {level}")
    if shutil.disk_usage(directory).free < RESERVE_BYTES:
        raise OSError("Insufficient microphone storage reserve")
    meta: dict[str, Any] = {
        "usb_id": alsa.USB_ID,
        "stream": (card / "stream0").read_text(),
        "rate": alsa.RATE,
        "channels": 1,
        "format": "S16_LE",
        "gain_step": level,
        "topic": "/oasis/station/microphone/flac",
        "published_bytes": 0,
        "frames": 0,
        "before": counters(card),
        "publisher": publish is not None,
    }
    info: Path = directory / "audio.json"
    info.write_text(json.dumps(meta, indent=2))
    transport: Transport | None = publish if isinstance(publish, Transport) else None
    start: float = time.monotonic()
    cpu: float = time.process_time()
    check_at: float = start + 1
    try:
        with (directory / "audio.pcm").open("xb") as raw, (
            directory / "audio.jsonl"
        ).open("x") as index:
            if not active():
                return
            with alsa.capture(lib, card) as pcm:
                meta["hw_params"] = (card / "pcm0c/sub0/hw_params").read_text()
                while active():
                    if time.monotonic() >= check_at:
                        if alsa.gain(lib, device) != level:
                            raise ValueError("Microphone gain changed")
                        if shutil.disk_usage(directory).free < RESERVE_BYTES:
                            raise OSError("Low microphone storage")
                        check_at = time.monotonic() + 1
                    packet: tuple[int, int, bytes] | None = alsa.read(lib, pcm)
                    if packet is None:
                        continue
                    stamp, span, data = packet
                    first: int = meta["frames"]
                    count: int = len(data) // alsa.WIDTH
                    raw.write(data)
                    index.write(
                        json.dumps(
                            {
                                "stamp_ns": stamp,
                                "query_ns": span,
                                "first": first,
                                "frames": count,
                            }
                        )
                        + "\n"
                    )
                    meta["frames"] += count
                    if publish:
                        try:
                            publish(stamp, first, data)
                            meta["published_bytes"] += len(data)
                        except Exception as exc:
                            meta["publisher_error"] = str(exc)
                            publish = None
    except Exception as exc:
        meta["error"] = str(exc)
        raise
    finally:
        meta.update(
            cpu_s=time.process_time() - cpu,
            elapsed_s=time.monotonic() - start,
            after=counters(card),
        )
        # Legacy published_bytes counts PCM submitted, not traffic on the wire.
        # Close only after the recording and ALSA handles have been finalized.
        if transport:
            try:
                meta["live_transport"] = transport.finish()
            except Exception as exc:
                meta["publisher_error"] = str(exc)
        meta["storage_bytes"] = sum(
            p.stat().st_size for p in directory.glob("audio.*") if p != info
        )
        info.write_text(json.dumps(meta, indent=2))
