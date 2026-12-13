################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read the pinned Phase 1 exports locally without loading any ROS adapter."""

from __future__ import annotations

import hashlib
import json
import os
from collections import Counter
from pathlib import Path
from typing import Any

import pytest

from oasis_control.train.incidents import Incident
from oasis_control.train.record import Record
from oasis_control.train.supervision import TrainDetector


# Each fixture identifies the original session, export checksum and expected
# review counts. Presence is optional on CI. An explicit root requires all 12
CASES: tuple[tuple[str, str, dict[str, int]], ...] = (
    (
        "20261213T000300.182327Z-2d92cee1",
        "b30cbb16293854e08b3d03a1c3e1918d4414bd51942a24f185642973d6053609",
        {"high_current": 1},
    ),
    (
        "20261213T004220.175151Z-b1966d69",
        "2f3134a6d2d3e98da571816785cc899e67908a99e911cb8d94d16392b705fcf5",
        {"contact_loss": 1, "high_current": 3},
    ),
    (
        "20261213T004404.900285Z-4df11548",
        "332e7ee1ca255945c31b93400cd6c8da212186cb0d119fbe5ddd3d1d29a57de1",
        {},
    ),
    (
        "20261213T004551.004697Z-1844fd65",
        "3a57a8b988a109fc70ac4c8153b02745dfef9c32b5e5ea40c9cdb571efeb4ac7",
        {},
    ),
    (
        "20261213T004638.810131Z-ca867b96",
        "b14f9bf0db01664d5f8e5bc54ef5ef06d220153cc9fd6631ad3ad5d0e4b3a229",
        {},
    ),
    (
        "20261213T004858.874480Z-6165181f",
        "5cc070ef4b16f2c613f3020516e5c7287ab3fb77bf8fe68de5a53da08d0a2660",
        {"contact_loss": 2},
    ),
    (
        "20261213T005000.527894Z-d523bb0f",
        "b3d91438de741ec3869c9e8d949dfff874f5410aad0dbfc7b232c88da3581644",
        {},
    ),
    (
        "20261213T005347.787877Z-7d8550ba",
        "69468cccc53319df0db4b123fc27b226c10688369ee5b35d3d089f2859003688",
        {"controller_gap": 16, "command_rejected": 1, "telemetry_gap": 1},
    ),
    (
        "20261213T005607.697648Z-0e95e614",
        "78f7465ecf5778b3b5d95e9b12fd78bcf53a70614a00eac7476180b8ed358bd3",
        {"share_shift": 1, "contact_loss": 1},
    ),
    (
        "20261213T005908.664954Z-30fd8f7e",
        "4c53dca715ef1b69336e5a6935f63ff204b4a65797afe31a18d3beb4f67b4419",
        {"controller_gap": 1, "command_rejected": 1, "contact_loss": 1},
    ),
    (
        "20261213T010150.945328Z-b8a6b7fd",
        "ae11e962df20a93b3181a03710474e18db31ac8edf8224f12cde4fa73684d6a7",
        {"share_shift": 1},
    ),
    (
        "20261213T012335.967167Z-0d3a7da3",
        "719ba285b849dc607372ab4df3f97108dfe7de425d63a375b04dbf9ca2a3f74b",
        {"share_shift": 2, "contact_loss": 1},
    ),
)


@pytest.mark.parametrize(
    ("name", "digest", "expected"), CASES, ids=[x[0] for x in CASES]
)
def test_original_manual_session(
    name: str, digest: str, expected: dict[str, int]
) -> None:
    root: Path = Path(
        os.environ.get("TRAIN_FIXTURES", "~/train-data/sessions")
    ).expanduser()
    path: Path = root / name
    if not path.is_dir() and "TRAIN_FIXTURES" not in os.environ:
        pytest.skip("External train telemetry unavailable")
    info: dict[str, Any] = json.loads((path / "manifest.yaml").read_text())
    assert info["session_id"] == name and info["state"] == "closed"
    start: int = info["started_ns"]
    detector: TrainDetector = TrainDetector(start)
    updates: list[Incident] = []
    checksum: Any = hashlib.sha256()
    with (path / "samples.jsonl").open("rb") as raw:
        for line in raw:
            checksum.update(line)
            updates.extend(detector.update(Record(**json.loads(line))))
    assert checksum.hexdigest() == digest
    updates.extend(detector.advance(info["ended_ns"]))
    assert not detector.state.active
    openings: list[Incident] = [e for e in updates if e.closed_ns is None]
    assert Counter(e.kind for e in openings) == expected
    assert len(updates) == 2 * len(openings)
    assert all(e.detected_ns >= e.onset_ns for e in updates)
    if name.endswith("0e95e614"):
        # Uninterrupted second lap starts at 49.648 s
        assert all(
            (e.closed_ns or e.detected_ns) - start < 49_648_000_000 for e in updates
        )
    if name.endswith("7d8550ba"):
        # Missing input precedes the first rejected trigger in the zero-output run
        assert openings[0].kind == "controller_gap"
        assert openings[0].onset_ns - start == 24_913_182_000
    if name.endswith("b8a6b7fd"):
        # The motor remained on the rails in the S-curve derailment
        assert 168.13 < (openings[0].onset_ns - start) * 1e-9 < 168.14
    if name.endswith("0d3a7da3"):
        # Electrical order for the operator-confirmed 3 foot failure
        first, second, loss = openings
        assert (
            first.kind == second.kind == "share_shift" and loss.kind == "contact_loss"
        )
        assert 599_000_000 < loss.onset_ns - first.onset_ns < 601_000_000
        assert loss.resolution is None
        assert updates[-1].resolution == "demand_changed"
