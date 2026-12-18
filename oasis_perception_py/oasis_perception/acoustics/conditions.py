################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Conservative, sound-independent criteria for paired listening."""

from __future__ import annotations

from oasis_perception.acoustics.air import UNKNOWN
from oasis_perception.acoustics.telemetry import Row


def route(data: Row) -> str:
    music: Row = data.get("spotify") or {}
    output: Row = data.get("output") or {}
    device: str = (music.get("device") or "").casefold()
    kind: str = (music.get("device_type") or "").casefold()
    if music.get("state") not in ("playing", "paused"):
        return UNKNOWN
    if "samsung" in device and kind in ("tv", "speaker", "avr", "stb"):
        return "Samsung · Spotify Connect"
    if "macbook" not in device or kind != "computer":
        return UNKNOWN
    name: str = output.get("name") or ""
    if output.get("transport") == "bltn" and "speakers" in name.casefold():
        return "MacBook speakers"
    if "samsung" in name.casefold():
        return "MacBook → Samsung"
    return "MacBook → " + name if name else UNKNOWN


def match_key(data: Row) -> tuple:
    music: Row = data.get("spotify") or {}
    output: Row = data.get("output") or {}
    return (
        music.get("state"),
        music.get("uri"),
        music.get("device"),
        music.get("spotify_volume_pct"),
        route(data),
        output.get("name"),
        output.get("internal_volume_pct"),
        output.get("muted"),
    )


def comparable(a: Row, b: Row) -> bool:
    key: tuple = match_key(a)
    # Samsung's physical gain is unknown, even with a Spotify app volume
    if (
        key != match_key(b)
        or None in key
        or key[4] != "MacBook speakers"
        or not key[1]
        or key[-1] is not False
    ):
        return False
    for host, count in (("macbook", 2), ("vision", 4), ("oceanplatform", 1)):
        x: Row = a["fans"].get(host, {})
        y: Row = b["fans"].get(host, {})
        if len(x) != count or x.keys() != y.keys():
            return False
        for k, v in x.items():
            # Allow fan jitter up to 100 RPM or 10 percent, with distinct off
            if (
                v is None
                or y[k] is None
                or min(v, y[k]) < 0
                or bool(v) != bool(y[k])
                or abs(v - y[k]) > max(100, 0.1 * min(v, y[k]))
            ):
                return False
    return True
