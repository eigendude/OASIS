################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Cumulative counters sampled on the owner thread during recording only."""

import gc
import resource
import threading
import time
from collections import deque


def counters() -> tuple[int, ...]:
    # A process-wide fallback would mix camera and journal worker waits
    if not hasattr(resource, "RUSAGE_THREAD"):
        return (time.monotonic_ns(), time.thread_time_ns())
    usage: resource.struct_rusage = resource.getrusage(resource.RUSAGE_THREAD)
    return (
        time.monotonic_ns(),
        time.thread_time_ns(),
        usage.ru_nvcsw,
        usage.ru_nivcsw,
        usage.ru_inblock,
        usage.ru_oublock,
        usage.ru_majflt,
    )


class OwnerTiming:
    """Bounded owner timing, used only in the dedicated Station process."""

    def __init__(self) -> None:
        self.returned: tuple[int, ...] = ()
        self.events: deque[tuple[int, ...]] = deque(maxlen=8)
        self.owner: int = threading.get_ident()
        self.started: tuple[int, ...] = ()
        # The long-lived ROS graph and imports dominate full collections.
        # Freeze only the startup generation, before accepting any drive.
        # New allocations remain collectable throughout the process lifetime.
        self.frozen: bool = not gc.get_freeze_count()
        if self.frozen:
            gc.collect()
            gc.freeze()
        gc.callbacks.append(self.collection)

    def collection(self, phase: str, info: dict[str, int]) -> None:
        if threading.get_ident() != self.owner:
            return
        if phase == "start":
            self.started = counters()[:2]
        elif self.started:
            self.events.append((info["generation"], *self.started, *counters()[:2]))
            self.started = ()

    def interval(self, entry: tuple[int, ...]) -> dict[str, object]:
        record: dict[str, object] = {
            "previous_return": self.returned,
            "owner_entry": entry,
            "collections": list(self.events),
        }
        self.events.clear()
        return record

    def close(self) -> None:
        gc.callbacks.remove(self.collection)
        if self.frozen:
            gc.unfreeze()
