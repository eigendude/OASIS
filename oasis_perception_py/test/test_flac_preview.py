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

import numpy as np
import pytest
from oasis_perception.acoustics.report import listening_copy
from oasis_perception.acoustics.report import listening_duration
from oasis_perception.acoustics.report import listening_path
from oasis_perception.acoustics.report import listening_samples


def test_preview(tmp_path: Path) -> None:
    pcm: np.ndarray = np.resize(np.array([-32768, -102, 0, 32767], dtype="<i2"), 48001)
    ext: str
    for ext in ("wav", "flac"):
        path: Path = tmp_path / f"listening.{ext}"
        listening_copy(path, pcm)
        assert listening_path(tmp_path, "listening") == path
        assert listening_duration(path) == 48001 / 48000
        assert listening_samples(path).tobytes() == pcm.tobytes()
    path.write_bytes(b"fLaC")
    with pytest.raises(ValueError):
        listening_duration(path)
