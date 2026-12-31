################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Canonical world/1-compatible value encoding without runtime imports."""

from __future__ import annotations

import json
from hashlib import sha256
from typing import Any


Record = dict[str, Any]


def encode(data: Record) -> bytes:
    return json.dumps(
        data, allow_nan=False, sort_keys=True, separators=(",", ":")
    ).encode()


def digest(data: Record) -> str:
    return sha256(encode(data)).hexdigest()


def unique(pairs: list[tuple[str, Any]]) -> Record:
    record: Record = dict(pairs)
    if len(record) != len(pairs):
        raise ValueError("Duplicate evidence key")
    return record


def decode(raw: bytes) -> Record:
    data: Record = json.loads(raw, object_pairs_hook=unique)
    if not isinstance(data, dict):
        raise ValueError("Expected evidence object")
    encode(data)
    return data
