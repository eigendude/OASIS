# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Test explicit console interrupts with real pipes and an isolated owner."""

from __future__ import annotations

import json
import os
import signal
import socket
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import resident
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_service import select_command


@pytest.mark.parametrize("packet", [b"\x03", b"{}\n\x03", b"\x03{}\n", b"{}\n", b""])
def test_challenge_pipe(packet: bytes) -> None:
    reader, writer = os.pipe()
    a, b = socket.socketpair()
    with a, b, os.fdopen(reader, "rb") as channel:
        os.write(writer, packet)
        if packet:
            try:
                resident.commit_response(a, channel.fileno())
            finally:
                os.close(writer)
            b.settimeout(1)
            assert b.recv(100) == (packet if packet == b"{}\n" else b"")
        else:
            os.close(writer)
            with pytest.raises(ConnectionError):
                resident.commit_response(a, channel.fileno())


@pytest.mark.parametrize("case", ["live", "early", "lost", "eof", "stale", "closing"])
def test_ticket_stop(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: str
) -> None:
    ticket: resident.Ticket = resident.Ticket(tmp_path, "original", "drive-118-0-0")
    assert ticket.create()
    request: Row = ticket.read()
    session: int = request["session"]
    commands: list[Row] = []
    index: int = 0

    def respond(root: Path, msg: Row) -> Row:
        nonlocal index
        if msg["action"] == "stop":
            commands.append(msg)
            if case == "lost":
                raise TimeoutError
            return {"phase": "withdrawal", "session": session}
        index += 1
        if index == 3:
            request["outcome"] = "completed"
            ticket.finish(request)
        if case == "stale" or (case == "early" and index == 1):
            return {"session": session + 1, "phase": "run"}
        return {
            "session": session,
            "phase": "withdrawal" if case == "closing" else "run",
        }

    monkeypatch.setattr(resident, "send", respond)
    monkeypatch.setattr(resident.time, "sleep", Mock())
    reader, writer = os.pipe()
    with os.fdopen(reader, "rb") as channel:
        if case != "eof":
            os.write(writer, b"\x03\x03")
        os.close(writer)
        resident.follow(tmp_path, "original", control=channel.fileno())
    expected: list[Row] = (
        [{"action": "stop", "session": session}]
        if case in ("live", "early", "lost")
        else []
    )
    assert commands == expected


def test_delayed_stop_cannot_cancel_another_drive() -> None:
    renew: Row = {"action": "renew", "session": 25}
    scoped: Row = {"action": "stop", "session": 24}
    assert select_command([scoped, renew], True, 25) == renew
    assert not select_command([scoped], False, 24)
    assert select_command([scoped], True, 24) == scoped
    assert select_command([scoped, dict(renew, session=24)], True, 24) == {
        "action": "stop"
    }
    assert select_command([{"action": "stop"}], False, 25) == {"action": "stop"}


@pytest.mark.parametrize("stage", ["challenge", "cruise", "lost"])
def test_ctrl_c(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
    stage: str,
) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    key, path = attend.identify(["drive", "--voltage", "5.5", "--attended"])
    preview: Row = {"generation": 10, "digest": "plan", "operation": "drive-118-0-0"}
    proposal: Row = {**preview, "resident": key, "challenge": "test"}
    live: Row = {"resident": key, "live": {"phase": "run", "pwm": 118}}
    end: Row = {
        "resident": key,
        "closed_ns": 10,
        "operation": preview["operation"],
        "stopped": "operator cancellation",
        "withdrawn": True,
        "booking": "archived",
    }

    # Model a terminal SIGINT and the marker forwarding the same interrupt
    def interrupt(*args: object) -> str:
        signal.raise_signal(signal.SIGINT)
        signal.raise_signal(signal.SIGINT)
        return "Cruising"

    before = signal.getsignal(signal.SIGINT)
    close: Mock = Mock()
    monkeypatch.setattr(attend, "coordinate", close)
    monkeypatch.setattr(attend, "drive_status", interrupt)
    if stage == "challenge":
        monkeypatch.setattr(attend, "recorder_ready", interrupt)
    code: str = f"""
import json,os,select,sys
print({json.dumps(proposal)!r}, flush=True)
if {stage != 'challenge'!r}:
    assert select.select([0], [], [], 2)[0]
    assert json.loads(sys.stdin.readline())["challenge"] == "test"
    print({json.dumps(live)!r}, flush=True)
assert select.select([0], [], [], 2)[0]
assert os.read(0, 32) == b"\\x03"
assert not select.select([0], [], [], 0.02)[0]
if {stage != 'lost'!r}:
    print({json.dumps(end)!r}, flush=True)
"""
    with pytest.raises(SystemExit) as status:
        attend.monitor(
            [sys.executable, "-IBS", "-c", code],
            key,
            path,
            preview,
            tmp_path if stage == "challenge" else None,
        )
    assert signal.getsignal(signal.SIGINT) == before
    err: str = capfd.readouterr().err
    assert "Traceback" not in err and err.count("Stopping train") == 1
    if stage == "lost":
        assert "Stop unverified" in str(status.value)
        assert path.exists()
        close.assert_not_called()
    else:
        assert status.value.code == 0 and not path.exists()
        close.assert_called_once_with("close", key)


def test_cancel_before_submission(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    (tmp_path / "train-tools").mkdir()
    (tmp_path / "train-tools/fleet.py").touch()
    monkeypatch.setattr(
        sys, "argv", ["train", "drive", "--voltage", "5.5", "--attended"]
    )
    monkeypatch.setattr(attend, "station_read", Mock(return_value={"ready": True}))
    launch: Mock = Mock()
    monkeypatch.setattr(attend, "monitor", launch)
    calls: list[tuple[str, str]] = []

    def coordinate(action: str, identifier: str) -> None:
        calls.append((action, identifier))
        if action == "claim":
            signal.raise_signal(signal.SIGINT)

    monkeypatch.setattr(attend, "coordinate", coordinate)
    with pytest.raises(SystemExit) as status:
        attend.main()
    assert status.value.code == 130
    assert calls == [("claim", calls[0][1]), ("cancel", calls[0][1])]
    assert not (tmp_path / ".local/state/oasis/train-console/outstanding.json").exists()
    launch.assert_not_called()
