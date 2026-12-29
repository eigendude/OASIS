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

import base64
import hashlib
import json
import math
from typing import Any

import pytest
from receiver import fields


TOPIC = "/nas/optical/hallway"
STAMP = 1798512305279026187


def raw(**kwargs: Any) -> str:
    row = {
        "schema": "oasis.hallway.optical/1",
        "camera": "hallway",
        "source_id": 8,
        "source": "native",
        "generation": 42,
        "sequence": 123,
        "sensor_ns": 31,
        "exposure_ns": STAMP,
        "revision": 1,
        "parent": None,
        "detector": "detector",
        "calibration": "a" * 64,
        "status": "observed",
        "support": True,
        "continuous": True,
        "candidates": [{"s_m": 0.32, "score": 1.0}],
        "done_ns": STAMP + 500,
        "available_mono_ns": 4,
        "start_mono_ns": 5,
        "done_mono_ns": 6,
    }
    return json.dumps(dict(row, **kwargs))


def test_roundtrip_identity() -> None:
    wire = raw(corridor_u8=base64.b64encode(bytes([0, 20, 255])).decode())
    x = fields(TOPIC, wire, STAMP + 1000, "test")
    assert x["exposure_ns"] == STAMP
    assert x["received_ns"] == STAMP + 1000
    assert x["publisher_id"] == "test"
    assert x["quantized"] and x["corridor"] == [0, 20 / 255, 1]
    assert x["digest"] == hashlib.sha256(wire.encode()).hexdigest()
    assert math.isnan(x["candidates"][0]["variance_m2"])
    assert not x["registered"]


@pytest.mark.parametrize(
    "change",
    [
        {"generation": True},
        {"sequence": -1},
        {"sensor_ns": 2.0},
        {"source_id": 1},
        {"source_bit": 2},
        {"revision": 2},
        {"candidates": [{}] * 3},
        {"corridor": [1.0, 1.0]},
        {"corridor_u8": "invalid"},
        {"corridor": [1.0, 2.0, 3.0]},
        {"exposure_ns": float(STAMP)},
        {"received_ns": STAMP + 1},
        {"timing_sd_ns": math.inf},
        {"done_mono_ns": 4},
        {"publisher": "a" * 97},
        {"detector": "x" * 65536},
        {"calibration": "z" * 64},
        {"schema": "oasis.hallway.optical/2"},
    ],
)
def test_malformed(change: dict[str, Any]) -> None:
    with pytest.raises(ValueError):
        fields(TOPIC, raw(**change), STAMP + 1000, "test")


def test_duplicate_key() -> None:
    with pytest.raises(ValueError):
        fields(TOPIC, '{"generation":123,' + raw()[1:], STAMP + 1000, "test")
