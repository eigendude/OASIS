################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Lossless capture metadata shared by the recorder and offline processing."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class Record:
    """One unresampled ROS observation. All clocks are integer Unix ns.

    received_ns is local callback entry. DDS fields can be unavailable.
    The native header and any nested stamps stay inside message.
    """

    topic: str
    received_ns: int
    message: dict[str, Any]
    source_ns: int | None = None
    dds_received_ns: int | None = None
    publisher: str | None = None
    sequence: int | None = None


def _portable(value: Any) -> Any:
    """Keep nonfinite measurements distinguishable in strict JSON."""
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, dict):
        return {key: _portable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_portable(item) for item in value]
    return value


def encode(value: object) -> str:
    try:
        return json.dumps(value, allow_nan=False, separators=(",", ":"))
    except ValueError:
        return json.dumps(_portable(value), allow_nan=False, separators=(",", ":"))
