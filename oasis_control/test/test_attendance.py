# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise foreground attendance independently of any live endpoint."""

from __future__ import annotations

import json
import os
import select
import socket
import tempfile
import time
from collections.abc import Iterator
from pathlib import Path
from threading import Thread

import pytest

from oasis_control.cli import train
from oasis_control.measurement.support import Row


@pytest.fixture
def console() -> Iterator[tuple[train.Attendance, int]]:
    read, write = os.pipe()
    try:
        pulse: train.Attendance = train.Attendance(read)
        os.write(write, f"{time.time_ns()}\n".encode())
        pulse.check()
        yield pulse, write
    finally:
        os.close(read)
        os.close(write)


@pytest.mark.parametrize("queued", [False, True])
def test_expiry_precedes_buffer(
    console: tuple[train.Attendance, int], monkeypatch: pytest.MonkeyPatch, queued: bool
) -> None:
    pulse, write = console
    last: float = pulse.received
    if queued:
        os.write(write, f"{time.time_ns()}\n".encode())
    monkeypatch.setattr(time, "monotonic", lambda: last + 0.204961212)
    with pytest.raises(RuntimeError, match="Attendance gap"):
        pulse.check()
    assert pulse.received == last
    assert bool(select.select([pulse.fd], [], [], 0)[0]) == queued


def test_pulse_before_delayed_reply(console: tuple[train.Attendance, int]) -> None:
    pulse, write = console
    with tempfile.TemporaryDirectory(dir="/tmp") as d, socket.socket(
        socket.AF_UNIX, socket.SOCK_DGRAM
    ) as owner:
        tmp_path: Path = Path(d)
        owner.bind(str(tmp_path / "control.sock"))
        owner.settimeout(1)
        stamp: int = time.time_ns()

        def respond() -> None:
            _, peer = owner.recvfrom(4096)
            os.write(write, f"{stamp}\n".encode())
            time.sleep(0.045)
            owner.sendto(b'{"reply":1}', peer)

        worker: Thread = Thread(target=respond)
        worker.start()
        try:
            assert train.send(tmp_path, {"action": "offline"}, pulse.wait) == {
                "reply": 1
            }
            assert pulse.stamp == stamp
            assert time.monotonic() - pulse.received > 0.01
        finally:
            worker.join()


def test_silent_pipe_expires_during_reply(
    console: tuple[train.Attendance, int],
) -> None:
    pulse, _ = console
    owner, peer = socket.socketpair()
    with owner, peer:
        with pytest.raises(RuntimeError):
            pulse.wait(owner)


def protective_state() -> Row:
    return {
        "phase": "idle",
        "session": 1798004297406366312,
        "protected": True,
        "estop": True,
        "manual_owner": "",
        "pending": False,
        "autonomous": False,
        "cruise": False,
        "park": False,
        "fault": "",
        "ff": [0, 0],
        "duty": 0.0,
        "programmed": 0,
        "endpoint": True,
        "volts": 0.0,
        "tap_v": [0.0, 0.0],
        "adc_age": 0.03916,
        "feed_age": 0.02079,
        "feed": {"alarm": False},
        "stop_ns": 1798004421992412750,
        "zero_ns": 1798004423002098000,
        "reason": "capture client failure",
    }


def test_protective_zero_is_not_ready() -> None:
    state: Row = protective_state()
    now: int = state["zero_ns"] + 1
    train.withdrawn(state, state["session"], now)
    assert state["estop"]
    with pytest.raises(RuntimeError):
        train.idle(state, None, now)
    cases: list[Row] = [
        {"protected": False},
        {"programmed": 89},
        {"tap_v": [4, 4]},
        {"zero_ns": state["stop_ns"]},
        {"session": 42},
        {"adc_age": 0.25},
        {"manual_owner": "pad"},
        {"pending": True},
        {"feed": {"alarm": True}},
    ]
    for bad in cases:
        with pytest.raises(RuntimeError):
            train.withdrawn({**state, **bad}, state["session"], now)


@pytest.mark.parametrize("event", ["stale", "duplicate", "reordered", "ahead", "clock"])
def test_bad_pulses_while_waiting(
    console: tuple[train.Attendance, int],
    monkeypatch: pytest.MonkeyPatch,
    event: str,
) -> None:
    pulse, write = console
    before: int = pulse.stamp
    incoming: list[int] = {
        "stale": [before + 1, before + 300_000_000],
        "duplicate": [before],
        "reordered": [before + 2, before + 1],
        "ahead": [before + 50_000_000],
        "clock": [before + 1],
    }[event]
    jump: int = {"stale": 300_000_000, "clock": -100_000_000}.get(event, 0)
    monkeypatch.setattr(time, "time_ns", lambda: before + jump)
    os.write(write, "".join(f"{v}\n" for v in incoming).encode())
    owner, peer = socket.socketpair()
    with owner, peer:
        peer.send(b"done")
        with pytest.raises(RuntimeError, match="Stale attendance"):
            pulse.wait(owner)


def test_foreground_cancellation_keeps_proof(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    console: tuple[train.Attendance, int],
) -> None:
    pulse, _ = console
    calls: list[str] = []
    (tmp_path / "17").mkdir()

    def exchange(root: Path, msg: Row, wait: object = None) -> Row:
        calls.append(msg["action"])
        if msg["action"] == "run":
            raise KeyboardInterrupt()
        if msg["action"] == "stop":
            return {"phase": "withdrawal"}
        return {**protective_state(), "session": 17, "stop_ns": 12, "zero_ns": 13}

    monkeypatch.setattr(train, "send", exchange)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    drive: train.Operation = object.__new__(train.Operation)
    drive.start = 1
    with pytest.raises(KeyboardInterrupt):
        train.operate(
            tmp_path,
            {"session": 17, "action": "run", "plan": {"seconds": 1}},
            drive,
            pulse,
        )
    assert calls == ["run", "stop", "status"]
    evidence: Row = json.loads((tmp_path / "17/failure.json").read_text())
    assert evidence["attendance_receipts"][-1][:2] == [pulse.stamp, pulse.received]
    assert evidence["cleanup"] == []
    assert evidence["verified_protective_withdrawal"] is True
    assert evidence["after"]["estop"] is True


@pytest.mark.parametrize("code", [0, 1])
def test_foreground_cadence(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], code: int
) -> None:
    """Readiness and slow output must not become synthetic heartbeats."""
    import io
    import subprocess
    import sys
    from unittest.mock import MagicMock

    from oasis_control.cli import attend

    now: float = 0.0
    sends: list[int] = []
    output: io.BytesIO = io.BytesIO(b"READY\n")
    proc: MagicMock = MagicMock()
    proc.__enter__.return_value = proc
    proc.stdout = output
    proc.stdin.write.side_effect = lambda value: sends.append(int(value))
    proc.poll.side_effect = lambda: None if now < 0.36 else 0
    proc.wait.return_value = code
    wakes: Iterator[float] = iter([0.013, 0.080, 0.1, 0.27, 0.37])

    def wake(
        read: object, write: object, errors: object, timeout: float
    ) -> tuple[list[int], list[int], list[int]]:
        nonlocal now
        if timeout == 6:
            return [1], [], []
        target: float = next(wakes)
        if target == 0.013:
            now = target
            return [1], [], []
        if target == 0.080:
            now += timeout + 0.004
        elif target == 0.1:
            now += timeout
        else:
            now = target
        return [], [], []

    monkeypatch.setattr(subprocess, "Popen", lambda *a, **k: proc)
    monkeypatch.setattr(select, "select", wake)
    monkeypatch.setattr(output, "fileno", lambda: 1)
    monkeypatch.setattr(os, "read", lambda *args: b"x")
    monkeypatch.setattr(time, "monotonic", lambda: now)
    monkeypatch.setattr(time, "time_ns", lambda: round(now * 1e9))
    monkeypatch.setattr(sys, "argv", ["attend", "observe", "3", "--attended"])
    with pytest.raises(SystemExit) as exit_info:
        attend.main()
    assert exit_info.value.code == code
    diagnostic: str = capsys.readouterr().err
    if code:
        assert [r[0] for r in json.loads(diagnostic)["attendance_writes"]] == sends
    else:
        assert not diagnostic
    assert sends == [0, 54_000_000, 100_000_000, 270_000_000]
