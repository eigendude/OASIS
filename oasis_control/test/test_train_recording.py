################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Session exclusivity, timestamp fidelity and offline report contracts."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

import oasis_msgs.msg
from oasis_control.ros.train_topics import capture_topics
from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.analysis import derive
from oasis_control.train.record import Record


def test_unknown_metadata_and_abandoned_capture(tmp_path: Path) -> None:
    root: Path = tmp_path / "train-data"
    with pytest.raises(InterruptedError):
        with session.recording(root) as first:
            assert session.active(root) == first
            session.save(first, session.manifest(first, 2, 42, {"motor_ids": None}))
            with pytest.raises(RuntimeError):
                with session.recording(root):
                    pytest.fail("Overlapping session")
            (first / "partial").write_bytes(b"preserved")
            raise InterruptedError
    assert session.active(root) is None
    with session.recording(root) as second:
        assert second != first
        assert (first / "partial").read_bytes() == b"preserved"
        manifest: dict[str, Any] = json.loads((first / session.MANIFEST).read_text())
        assert manifest["metadata"]["motor_ids"] is None
        assert manifest["ended_ns"] is None
    assert all(
        (root / name).is_dir() for name in ("reports", "loads", "motors", "sessions")
    )


def test_refuse_source_tree(tmp_path: Path) -> None:
    (tmp_path / ".git").mkdir()
    with pytest.raises(ValueError):
        session.prepare(tmp_path / "recordings")


def test_exact_clocks_separate_meters_and_native_states(tmp_path: Path) -> None:
    stamp: int = 1_797_114_167_662_074_925
    meter: dict[str, Any] = {
        "voltage": 1.01,
        "power": 0.22,
        "current": 0.3,
        "overcurrent": False,
        "status": 0,
    }
    records: list[Record] = [
        Record(
            topics.INPUT,
            stamp + 13,
            {
                "header": {"stamp": {"sec": 12, "nanosec": 123}},
                "digital_buttons": [{"name": "b", "pressed": 1}],
            },
            stamp,
            stamp + 3,
            "p1",
            4,
        ),
        Record(topics.METERS[0], stamp + 14, meter, stamp + 1),
        Record(
            topics.METERS[1],
            stamp + 15,
            dict(meter, current=0.55, overcurrent=True),
            stamp + 1,
        ),
        Record(
            topics.METERS[1],
            stamp + 18,
            dict(meter, current=float("nan"), status=2),
            stamp + 2,
        ),
        Record(
            topics.CONDUCTOR,
            stamp + 20,
            {"motor_ff1_count": 4, "motor_ff2_count": 0},
            stamp + 3,
        ),
        Record(
            topics.CONDUCTOR,
            stamp + 22,
            {"motor_ff1_count": 5, "motor_ff2_count": 0},
            stamp + 4,
        ),
        Record(topics.ESTOP, stamp + 24, {"data": False}, stamp + 5),
        Record(topics.ESTOP, stamp + 25, {"data": True}, stamp + 6),
        Record(
            topics.ADC,
            stamp + 26,
            {"readings": [{"analog_pin": 0, "analog_value": 1.0}]},
            stamp + 7,
        ),
        Record(
            topics.ADC,
            stamp + 27,
            {"readings": [{"analog_pin": 0, "analog_value": 0.65}]},
            stamp + 8,
        ),
        Record(topics.CHECKERBOARD, stamp + 30, {"data": False}),
    ]
    summary: dict[str, Any] = derive(records, tmp_path, 2, 500_000_000, None)
    samples: list[dict[str, Any]] = [
        json.loads(line)
        for line in (tmp_path / "samples.jsonl").read_text().splitlines()
    ]
    assert len(samples) == len(records)
    assert samples[0] == vars(records[0])
    assert [row["message"]["current"] for row in samples[1:4]] == [0.3, 0.55, "nan"]
    assert samples[-1]["source_ns"] is None
    assert not summary["end_known"]
    assert summary["supply_adc_saturated_samples"] == 1
    assert summary["initial_fault_counts"] == {
        "motor_ff1_count": 4,
        "motor_ff2_count": 0,
    }
    assert summary["observed_faults"] == {
        "motor_ff1_count": 1,
        f"{topics.METERS[1]}/overcurrent_samples": 1,
        f"{topics.METERS[1]}/non_ok_samples": 1,
    }
    assert topics.TRACTION in summary["missing_streams"]
    assert topics.PWM not in summary["missing_streams"]
    events: list[dict[str, Any]] = [
        json.loads(line)
        for line in (tmp_path / "events.jsonl").read_text().splitlines()
    ]
    assert [
        (e["previous"], e["value"]) for e in events if e["kind"] == "motor_ff1_count"
    ] == [(None, 4), (4, 5)]
    assert any(e["kind"] == "estop" and e["value"] and not e["initial"] for e in events)
    assert [e["value"] for e in events if e["kind"] == "supply_adc_saturated"] == [
        True,
        False,
    ]
    assert any(e["kind"] == "meter_status" and e["value"] == 2 for e in events)
    assert any(
        e["kind"] == "overcurrent" and e["value"] and e["topic"] == topics.METERS[1]
        for e in events
    )
    with pytest.raises(FileExistsError):
        derive([], tmp_path, 2, 500_000_000, 0)


def test_optional_status_keeps_legacy_stream_requirements(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delattr(oasis_msgs.msg, "TractionStatus", raising=False)
    assert capture_topics() == topics.TOPICS
    monkeypatch.setattr(oasis_msgs.msg, "TractionStatus", object, raising=False)
    assert capture_topics().keys() - topics.TOPICS.keys() == {
        topics.STATUS,
        topics.TRACTION_EVENT,
    }
    assert topics.STATUS not in topics.TOPICS
    msg: dict[str, Any] = {
        "owner": "autonomous",
        "owner_id": "test",
        "permitted": True,
        "reason": "accepted",
        "stop_reason": "",
    }
    summary: dict[str, Any] = derive(
        [
            Record(topics.STATUS, 20, msg, 19),
            Record(
                topics.TRACTION_EVENT,
                21,
                {"data": json.dumps({"stamp_ns": 17, "phase": "ready"})},
                20,
            ),
        ],
        tmp_path,
        2,
        100,
        22,
    )
    assert summary["samples"][topics.STATUS] == 1
    assert topics.STATUS not in summary["missing_streams"]
    assert summary["event_rows"]["owner"] == 1
    assert summary["event_rows"]["traction_event"] == 1
