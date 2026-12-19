################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import ctypes as ct
from pathlib import Path
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_drivers.audio import usb_mic as alsa
from oasis_drivers.audio.alsa import blocks
from oasis_drivers.audio.live_flac import FRAMES


def device(root: Path) -> Path:
    card: Path = root / "card7"
    card.mkdir()
    (card / "usbid").write_text("046d:0a03\n")
    (card / "stream0").write_text(
        "Capture:\n Altset 1\n Format: S16_LE\n Channels: 1\n Rates: 44100, 48000\n"
    )
    (card / "usbmixer").write_text(
        'Control: name="Mic Capture Volume"\nControl: name="Mic Capture Switch"'
    )
    return card


def test_require_exact_native_mode_and_unprocessed_controls(tmp_path: Path) -> None:
    card: Path = device(tmp_path)
    assert alsa.discover(tmp_path) == card
    with (card / "usbmixer").open("a") as out:
        out.write('\nControl: name="Auto Gain Control"')
    with pytest.raises(ValueError, match="mixer"):
        alsa.discover(tmp_path)
    (card / "stream0").write_text(
        "Capture: Altset 1 Format: S16_LE Channels: 2 Rates: 48000"
    )
    with pytest.raises(ValueError, match="native"):
        alsa.discover(tmp_path)
    (card / "usbid").write_text("1234:5678")
    with pytest.raises(ValueError, match="Expected one"):
        alsa.discover(tmp_path)


def test_native_read() -> None:
    lib = Mock()
    lib.snd_pcm_avail.side_effect = [47, FRAMES, FRAMES]
    lib.snd_pcm_readi.side_effect = [FRAMES, 17]
    lib.snd_pcm_avail_delay.return_value = 0
    stream = blocks(lib, ct.c_void_p(), 1)
    with patch("oasis_drivers.audio.alsa.time.sleep"), patch(
        "oasis_drivers.audio.alsa.time.time_ns",
        side_effect=[30000000, 30000002, 40000000, 40000002],
    ):
        assert next(stream) == (0, 0, b"")
        lib.snd_pcm_readi.assert_not_called()
        assert next(stream) == (10000001, 2, bytes(FRAMES * 2))
        assert len(next(stream)[2]) == 34


def test_native_buffer_survives_recorder_stall(tmp_path: Path) -> None:
    """Preserve the native period and buffer more than four periods."""
    card = device(tmp_path)
    params = card / "pcm0c/sub0/hw_params"
    params.parent.mkdir(parents=True)
    params.write_text(
        "format: S16_LE\nchannels: 1\nrate: 48000 (48000/1)\n"
        "period_size: 1920\nbuffer_size: 30720\n"
    )
    lib = Mock()
    for name in (
        "open",
        "format_value",
        "hw_params_malloc",
        "hw_params_any",
        "hw_params_set_access",
        "hw_params_set_format",
        "hw_params_set_channels",
        "hw_params_set_rate",
        "hw_params_set_period_size",
        "hw_params_set_buffer_size",
        "hw_params",
        "start",
    ):
        getattr(lib, "snd_pcm_" + name).return_value = 0
    with alsa.capture(lib, card):
        size = lib.snd_pcm_hw_params_set_buffer_size.call_args
        assert size and size.args[2].value >= 48000 // 2
        assert lib.snd_pcm_hw_params_set_period_size.call_args.args[2].value == 1920
    lib.snd_pcm_hw_params_free.assert_called_once()
    lib.snd_pcm_close.assert_called_once()
