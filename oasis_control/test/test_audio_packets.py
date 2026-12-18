################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import ctypes as ct
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest

from oasis_control.acoustics import alsa


def test_wait_before_reading_partial_usb_packets() -> None:
    lib: MagicMock = MagicMock()
    pcm: ct.c_void_p = ct.c_void_p()
    lib.snd_pcm_avail.return_value = 48
    with patch.object(alsa.time, "sleep") as sleep:
        assert alsa.read(lib, pcm) is None
        sleep.assert_called_once_with(0.019)
    lib.snd_pcm_readi.assert_not_called()
    lib.snd_pcm_avail.return_value = 1920
    lib.snd_pcm_readi.return_value = 960
    lib.snd_pcm_avail_delay.return_value = 0
    result: tuple[int, int, bytes] | None = alsa.read(lib, pcm)
    assert result and len(result[2]) == 1920
    lib.snd_pcm_avail.return_value = -32
    with pytest.raises(OSError):
        alsa.read(lib, pcm)
