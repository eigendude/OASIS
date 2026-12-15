################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Spotify Connect read-only playback with a single PKCE scope."""

from __future__ import annotations

import json
import os
import tempfile
import time
from pathlib import Path
from typing import Any
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request
from urllib.request import urlopen


SCOPE: str = "user-read-playback-state"
PLAYER: str = "https://api.spotify.com/v1/me/player"
TOKEN: str = "https://accounts.spotify.com/api/token"
Data = dict[str, Any]


def playback(data: Data, observed: int) -> Data:
    item: Data = data.get("item") or {}
    device: Data = data.get("device") or {}
    active: bool = device.get("is_active") is True
    return {
        "stamp_ns": observed,
        "state": "playing" if data.get("is_playing") else "paused",
        "spotify_timestamp_ms": data.get("timestamp"),
        "progress_ms": data.get("progress_ms"),
        "track": item.get("name"),
        "uri": item.get("uri"),
        "artist": ", ".join(a["name"] for a in item.get("artists", []) if a.get("name"))
        or None,
        "device": device.get("name") if active else None,
        "device_type": device.get("type") if active else None,
        "spotify_volume_pct": device.get("volume_percent") if active else None,
    }


def save(path: Path, grant: Data) -> None:
    if grant["scope"] != SCOPE or not grant.get("refresh_token"):
        raise ValueError("Expected a playback-state-only PKCE grant")
    path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        json.dump(grant, f)
    os.replace(f.name, path)


class Player:
    def __init__(self, path: Path) -> None:
        self.path: Path = path
        self.retry: float = 0

    def current(self) -> Data:
        if not self.path.exists():
            return {"state": "authorization_required"}
        if time.monotonic() < self.retry:
            return {"state": "backoff"}
        try:
            token: Data = json.loads(self.path.read_text())
            if token.get("scope") != SCOPE:
                return {"state": "scope_mismatch"}
            if token.get("expires_at", 0) < time.time() + 60:
                body: bytes = urlencode(
                    {
                        "grant_type": "refresh_token",
                        "refresh_token": token["refresh_token"],
                        "client_id": token["client_id"],
                    }
                ).encode()
                with urlopen(TOKEN, body, timeout=4) as response:
                    renewed: Data = json.load(response)
                token.update(renewed)
                token["expires_at"] = time.time() + renewed["expires_in"]
                save(self.path, token)
            request: Request = Request(
                PLAYER,
                headers={"Authorization": "Bearer " + token["access_token"]},
                method="GET",
            )
            start: int = time.time_ns()
            with urlopen(request, timeout=4) as response:
                if response.status == 204:
                    return {"state": "no_playback"}
                item: Data = json.load(response)
                return playback(item, (time.time_ns() + start) // 2)
        except HTTPError as exc:
            self.retry = time.monotonic() + max(
                5, int(exc.headers.get("Retry-After", "30"))
            )
            return {
                "state": (
                    "authorization_required"
                    if exc.code in (401, 403)
                    else "api_unavailable"
                )
            }
        except (OSError, ValueError, KeyError, TypeError):
            self.retry = time.monotonic() + 15
            return {"state": "unavailable"}
