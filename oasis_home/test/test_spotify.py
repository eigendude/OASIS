################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from pathlib import Path
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest

from oasis_home.playback.spotify import PLAYER
from oasis_home.playback.spotify import SCOPE
from oasis_home.playback.spotify import Player
from oasis_home.playback.spotify import playback
from oasis_home.playback.spotify import save


def test_read_only(tmp_path: Path) -> None:
    path: Path = tmp_path / "token"
    source: Player = Player(path)
    assert source.current()["state"] == "authorization_required"
    with pytest.raises(ValueError):
        save(path, {"scope": SCOPE + " user-modify-playback-state"})
    save(
        path,
        {
            "scope": SCOPE,
            "access_token": "fake",
            "refresh_token": "fake",
            "expires_at": 9999999999,
        },
    )
    assert path.stat().st_mode & 0o777 == 0o600
    with patch("oasis_home.playback.spotify.urlopen") as request:
        response: MagicMock = request.return_value.__enter__.return_value
        response.status = 204
        assert source.current()["state"] == "no_playback"
        assert request.call_args.args[0].full_url == PLAYER
        assert request.call_args.args[0].get_method() == "GET"


def test_generic_active_device() -> None:
    row: dict[str, object] = playback(
        {
            "is_playing": True,
            "device": {"is_active": True, "name": "HDMI"},
            "progress_ms": 0,
        },
        10,
    )
    assert row["device"] == "HDMI" and row["progress_ms"] == 0
    assert row["spotify_volume_pct"] is None and row["artist"] is None
    assert (
        playback({"device": {"is_active": False, "name": "TV"}}, 11)["device"] is None
    )
