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

import resource
import time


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
