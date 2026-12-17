################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise on-demand input without opening a microphone."""

from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest

from oasis_drivers.audio import core_audio
from oasis_drivers.audio.live_flac import FRAMES


MAC: dict[str, object] = {
    "name": "MacBook Pro Microphone",
    "max_input_channels": 1,
    "hostapi": 0,
}
APIS: list[dict[str, str]] = [{"name": "Core Audio"}]


def test_fixed_input() -> None:
    other: dict[str, object] = dict(MAC, name="Wireless Controller")
    assert core_audio.device_index([other, MAC], APIS) == 1
    for devices in ([other], [MAC, MAC], [dict(MAC, max_input_channels=0)]):
        with pytest.raises(ValueError):
            core_audio.device_index(devices, APIS)
    with pytest.raises(ValueError):
        core_audio.device_index([MAC], [{"name": "ALSA"}])


def test_adc_clock_and_release() -> None:
    sd: MagicMock = MagicMock()
    sd.PortAudioError = RuntimeError
    sd.CallbackAbort = InterruptedError
    sd.query_devices.return_value = [MAC]
    sd.query_hostapis.return_value = APIS
    handle: MagicMock = sd.RawInputStream.return_value
    handle.__enter__.return_value.time = 15.0
    pcm: bytes = bytes(FRAMES * 2)
    with patch.object(core_audio, "import_module", return_value=sd), patch.object(
        core_audio.time, "time_ns", return_value=20_000_000_000
    ):
        with core_audio.capture() as blocks:
            receive: Any = sd.RawInputStream.call_args.kwargs["callback"]
            receive(pcm, FRAMES, SimpleNamespace(inputBufferAdcTime=14.98), False)
            assert next(blocks) == (19_980_000_000, pcm)
            with pytest.raises(InterruptedError):
                receive(pcm, FRAMES, SimpleNamespace(inputBufferAdcTime=15.0), True)
            with pytest.raises(OSError):
                next(blocks)
    handle.__exit__.assert_called_once()
