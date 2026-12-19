################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Safety boundaries for the passive transport and disconnected plant."""

from __future__ import annotations

import json
import socket
from pathlib import Path
from typing import Any

import pytest

from oasis_control.nodes.train_shadow import passive_inputs
from oasis_control.nodes.train_shadow import previous
from oasis_control.nodes.train_shadow import seal
from oasis_control.nodes.train_shadow import send
from oasis_control.nodes.train_shadow import verify
from oasis_control.train.control import Inputs
from oasis_control.train.simulate import experiment


def test_live_observations_have_no_actuation_path() -> None:
    live = experiment()
    for n in range(1, 60):
        clock: int = n * 50_000_000
        rows: dict[str, dict[str, Any]] = {
            k: {
                "source": clock - 10,
                "receipt": clock - 5,
                "done": clock,
                "value": value,
            }
            for k, value in (
                ("rail", [None, 0.0]),
                ("view", [50.0, False]),
                ("feed", [0.115, 0.052]),
            )
        }
        i: Inputs = passive_inputs(
            n * 0.05, clock, [dict(kind=k, **v) for k, v in rows.items()]
        )
        assert not i.endpoint and not i.clear and not i.authority
        assert i.rail and i.rail.value.count is None
        assert live.tick(i).pwm == 0
    assert live.motion.pose.resting(i.now)
    assert live.motion.reason == "authority"


def test_no_reader_never_blocks() -> None:
    a, b = socket.socketpair(type=socket.SOCK_DGRAM)
    with a, b:
        assert not all(send(a, {"row": " " * 2048}) for _ in range(5000))


def test_audit_rejects_missing_or_active_rows(tmp_path: Path) -> None:
    path: Path = tmp_path / "run.jsonl"
    path.with_suffix(".json").write_text('{"cycles":1}')
    row: dict[str, Any] = {
        "seq": 0,
        "now": 0,
        "wall": 0,
        "inputs": [],
        "passive": 0,
        "simulated": 0,
        "simulated_output": 0,
        "phase": "acquire",
        "reason": "",
        "gap": 0,
        "dispatch": 0.001,
        "rest": False,
        "view_quality": "missing",
        "feed_quality": "missing",
    }
    path.write_text(json.dumps(row))
    assert verify(path) == 1
    archived: Path = tmp_path / "archive.jsonl"
    archived.write_bytes(path.read_bytes())
    seal(archived, {"cycles": 1, "lost": 0, "exit": [0]})
    assert len(previous(archived)) == 64
    with pytest.raises(FileExistsError):
        seal(archived, {"cycles": 1})
    archived.write_bytes(archived.read_bytes() + b" ")
    with pytest.raises(ValueError, match="damaged"):
        previous(archived)
    row["passive"] = 1
    path.write_text(json.dumps(row))
    with pytest.raises(ValueError, match="mismatch"):
        verify(path)
    path.write_text("")
    with pytest.raises(ValueError, match="Incomplete"):
        verify(path)


def test_shared_reader_preserves_earlier_exposures() -> None:
    rows: list[dict[str, Any]] = [
        {
            "source": n * 100000000,
            "receipt": 800000000,
            "done": 900000000,
            "kind": "shared",
            "value": [float(n), False],
        }
        for n in (2, 4, 3)
    ]
    i: Inputs = passive_inputs(1, 1000000000, rows)
    assert len(i.views) == 1 and i.views[0].source == pytest.approx(0.4)
    assert [f.source for f in i.history] == pytest.approx([0.2, 0.3])
    assert not i.endpoint and not i.authority and not i.clear
