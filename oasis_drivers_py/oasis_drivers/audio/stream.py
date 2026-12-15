################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Hand off at most four packets without waiting for a downstream reader."""

from __future__ import annotations

import uuid
from collections.abc import Callable
from collections.abc import Iterable
from datetime import datetime
from datetime import timezone
from queue import Full
from queue import Queue
from typing import NamedTuple

from oasis_drivers.audio.live_flac import WIDTH


class Block(NamedTuple):
    # UTC start and random suffix, unique to one PCM open
    session: str
    # Unix nanoseconds at the first frame of this block
    stamp: int
    # Zero-based frame offset including any discarded blocks
    first: int
    # Cumulative full-queue losses before this block
    drops: int
    # Native mono signed 16-bit little-endian samples
    pcm: bytes


def pump(
    source: Iterable[tuple[int, bytes]],
    active: Callable[[], bool],
    pending: Queue[Block],
    wake: Callable[[], None],
) -> None:
    session: str = (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ-") + uuid.uuid4().hex[:8]
    )
    first: int = 0
    drops: int = 0
    for stamp, pcm in source:
        if not active():
            break
        if not pcm:
            continue
        try:
            pending.put_nowait(Block(session, stamp, first, drops, pcm))
        except Full:
            drops += 1
        else:
            wake()
        first += len(pcm) // WIDTH
