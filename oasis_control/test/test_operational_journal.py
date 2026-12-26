# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Owner progress, bounded queues and independent withdrawal evidence."""

from __future__ import annotations

import io
import json
import time
from pathlib import Path
from threading import Event
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.cli import train
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.train import journal as storage
from oasis_control.train.experiment import Evidence
from oasis_control.train.journal import Journal


def test_backpressure() -> None:
    entered: Event = Event()
    unblock: Event = Event()

    class Slow(io.StringIO):
        def write(self, text: str, /) -> int:
            entered.set()
            unblock.wait(2)
            return super().write(text)

    journal: Journal = Journal(Slow(), 1)
    try:
        journal.offer({"seq": 1})
        assert entered.wait(1)
        journal.offer({"seq": 2})
        with pytest.raises(BufferError):
            journal.offer({"seq": 3})
        journal.progress -= 1
        with pytest.raises(TimeoutError):
            journal.check()
    finally:
        unblock.set()
        journal.close()
    assert journal.written == 2


def test_slow_drive_log_does_not_define_meter_freshness() -> None:
    entered: Event = Event()
    unblock: Event = Event()

    class Slow(io.StringIO):
        def write(self, text: str, /) -> int:
            entered.set()
            unblock.wait(2)
            return super().write(text)

    lines: list[str] = []

    class Store(Slow):
        def write(self, text: str, /) -> int:
            lines.append(text)
            return super().write(text)

    journal: Journal = Journal(Store(), drive=True)
    try:
        journal.offer({"seq": 0})
        assert entered.wait(1)
        journal.progress -= 1
        journal.check()
        # Thirty seconds of nominal 20 Hz receipts while disk is blocked.
        # Yield to the encoder every 100 receipts, never to the file.
        assert journal.encoded is not None
        for seq in range(1, 601):
            journal.offer({"seq": seq, "data": "a" * 8000})
            if seq % 100 == 0:
                deadline: float = time.monotonic() + 1
                while journal.encoded.qsize() < seq and time.monotonic() < deadline:
                    time.sleep(0.001)
                assert journal.encoded.qsize() == seq
        assert journal.written == 0
        # Same gap as session 1798148358349947483, before either output file
        # or console delivery can influence the timing test
        evidence: Evidence = Evidence({})
        for kind in ("filtered", "raw"):
            evidence.last[kind] = 1798148382800164584
            stamp: int = 1798148382856956472
            row: Row = {"kind": kind, "quality": "startup", "ns": stamp}
            with pytest.raises(ValueError, match=f"{kind} gap 56791888 ns"):
                evidence.check([row], stamp)
    finally:
        unblock.set()
        journal.close()
    assert journal.written == 601
    assert [json.loads(line)["seq"] for line in lines] == list(range(601))
    assert journal.bytes_written == sum(map(len, lines))


@pytest.mark.parametrize("limit", ["DRIVE_BYTES", "DRIVE_ROWS"])
def test_drive_storage_limit(limit: str, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(storage, limit, 0)
    log: Journal = Journal(io.StringIO(), drive=True)
    log.offer({"seq": 0})
    with pytest.raises(RuntimeError, match="storage backlog full"):
        log.close()
    assert not log.written


def test_write_error() -> None:
    stream: Any = Mock()
    stream.write.side_effect = OSError("full")
    journal: Journal = Journal(stream)
    journal.offer({"seq": 0})
    with pytest.raises(RuntimeError, match="full"):
        journal.close()


def test_execution_progress_is_distinct_from_attendance() -> None:
    owner: Experiment = object.__new__(Experiment)
    owner.resident = False
    owner.attendance = 0
    state: Row = {"electrical_ready": True, "sources_ready": True}
    owner.supervision({"attendance": 5.0, "sent": 5.01}, state, 5.05)
    owner.supervision({}, state, 5.19)
    with pytest.raises(ValueError, match="expired"):
        owner.supervision({"attendance": 5.0, "sent": 5.21}, state, 5.21)
    with pytest.raises(ValueError, match="ambiguous"):
        owner.supervision(
            {"attendance": 5.2, "sent": 5.21}, {"sources_ready": False}, 5.22
        )
    with pytest.raises(ValueError, match="receipt"):
        owner.supervision({"attendance": 6.0, "sent": 5.21}, state, 5.22)


def test_owner_and_withdrawal_fail(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "17").mkdir()
    calls: list[str] = []

    def fail(root: Path, request: Row, wait: Any = None) -> Row:
        assert root == tmp_path
        action: str = request["action"]
        calls.append(action)
        raise TimeoutError(action)

    monkeypatch.setattr(train, "send", fail)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    pulse: Any = Mock(
        start=time.monotonic(), received=time.monotonic(), receipts=[], checked=0.0
    )
    drive: Any = Mock(start=0)
    with pytest.raises(TimeoutError, match="run") as error:
        train.operate(
            tmp_path,
            {"session": 17, "action": "run", "plan": {"seconds": 1}},
            drive,
            pulse,
        )
    assert calls == ["run", "stop", "status"]
    assert len(error.value.__notes__) == 2
    assert len(json.loads((tmp_path / "17/failure.json").read_text())["cleanup"]) == 2


def test_operational_wire_contract(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    requests: list[Row] = []

    def owner(root: Path, msg: Row, wait: Any = None) -> Row:
        assert root == tmp_path
        assert wait == pulse.wait
        requests.append(msg)
        if len(requests) == 1:
            return {"session": 32, "pending": True, "phase": "run"}
        if len(requests) == 2:
            return {"session": 32, "pending": True, "phase": "withdrawal"}
        return {
            "session": 32,
            "pending": False,
            "phase": "idle",
            "reason": "completed",
            "zero_ns": 123,
        }

    monkeypatch.setattr(train, "send", owner)
    pulse: Any = Mock(
        start=time.monotonic(), received=time.monotonic(), receipts=[], checked=0.0
    )
    drive: Any = Mock(start=0)
    drive.step.return_value = {"index": 1}
    train.operate(
        tmp_path,
        {
            "action": "run",
            "session": 32,
            "plan": {"seconds": 1},
            "recording": "operational",
        },
        drive,
        pulse,
    )
    assert [m["action"] for m in requests] == ["run", "renew", "status"]
    assert requests[0]["mode"] == "event"
    assert all(
        "reader" not in m and m["attendance"] == pulse.received for m in requests
    )
    assert requests[1]["index"] == 1
    drive.step.assert_called_once()


def test_protect_and_persistence_fail() -> None:
    from oasis_control.input.station_input import StationInput

    station: Any = Mock(_lease="pad")
    station.release.side_effect = OSError("publish zero")
    station._persist.side_effect = OSError("latch disk")
    with pytest.raises(OSError, match="publish zero") as error:
        StationInput.protect(station)
    station._persist.assert_called_once_with(True)
    assert "latch disk" in str(error.value.__notes__)


def test_primary_owner_failure() -> None:
    owner: Any = Mock(trace=True, stopped=0, timing={}, result={})
    owner.station.protect.side_effect = OSError("withdraw")
    with pytest.raises(ValueError, match="feedback") as error:
        try:
            raise ValueError("feedback")
        except ValueError as exc:
            Experiment.end(owner, str(exc), True)
    assert "withdraw" in str(error.value.__notes__)
    assert owner.result["failure"] == "feedback"
    assert "withdraw" in owner.result["withdrawal_error"]


def test_missing_origin_reason(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    index = tmp_path / "routes.json"
    index.write_text('{"lap":"id"}')
    index.chmod(0o400)
    monkeypatch.setenv("OASIS_TRAIN_ROUTES", str(index))
    monkeypatch.setattr(
        train,
        "send",
        Mock(
            return_value={
                "plan": {"digest": "id", "request": {"operation": "lap"}, "issues": []},
                "operation_version": 1,
                "observer": True,
                "electrical_ready": True,
                "sources_ready": True,
                "camera_age": 0.125,
                "view": {},
            }
        ),
    )
    with pytest.raises(RuntimeError, match="camera_age=0.125, rear_m=None"):
        train.prepare(tmp_path, "lap")


def test_diagnostic_disk_reserve(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from types import SimpleNamespace

    monkeypatch.setattr(
        storage.os, "fstatvfs", lambda fd: SimpleNamespace(f_bavail=1, f_frsize=4096)
    )
    path: Path = tmp_path / "owner.jsonl"
    writer: Journal = Journal(path, drive=True)
    writer.offer({"seq": 0})
    writer.worker.join(1)
    assert isinstance(writer.error, OSError) and not writer.written
    owner: Experiment = object.__new__(Experiment)
    owner.trace = writer
    owner.result = {"drive": {"pwm": 106}, "diagnostic_loss": 0}
    owner.offer({"seq": 1})
    assert owner.result["diagnostic_loss"] == 1
    assert "reserve" in owner.result["diagnostic_error"]
    with pytest.raises(RuntimeError, match="disk reserve"):
        writer.close()
    assert path.read_bytes() == b""


def test_worker_exit_precedes_next_command() -> None:
    from oasis_control.nodes.station_service import StationService

    service: Any = Mock()
    service.worker.is_alive.return_value = False
    service.observer.is_alive.return_value = True
    service.commands.recvmsg.side_effect = BlockingIOError
    service.mirror = None
    service.receipts = []
    owner: Any = service.experiment
    owner.trace = owner.resident = True
    owner.handoff = False
    StationService.update(service)
    owner.end.assert_called_once_with("Resident worker exited", True)
    assert owner.method_calls[0][0] == "end"
    assert owner.tick.call_args.args[0] == {}
