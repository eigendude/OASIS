# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Console loss, local execution and fail-closed historical records."""

from __future__ import annotations

import json
import shlex
import socket
import subprocess
import sys
import time
from contextlib import nullcontext
from pathlib import Path
from threading import Thread
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.cli import resident
from oasis_control.cli import train
from oasis_control.measurement.support import Row


def test_resident_launcher(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Pass the management launcher's exact argv into the Station parser."""
    from oasis_control.cli import attend

    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("OASIS_STATION_DIR", str(tmp_path))
    args: list[str] = ["train", "laps", "5", "--pwm", "89", "--attended"]
    monkeypatch.setattr(sys, "argv", args)
    monitor: Mock = Mock()
    submit: Mock = Mock()
    prepare: Mock = Mock(return_value={})
    execute: Mock = Mock(return_value={})
    monkeypatch.setattr(attend, "monitor", monitor)
    monkeypatch.setattr(attend.subprocess, "Popen", Mock(side_effect=AssertionError))
    monkeypatch.setattr(resident, "submit", submit)
    monkeypatch.setattr(train, "prepare", prepare)
    monkeypatch.setattr(train, "execute", execute)
    attend.main()
    monitor.assert_called_once()
    command, identifier, path = monitor.call_args.args
    assert identifier and json.loads(path.read_bytes())["key"] == identifier
    remote: list[str] = shlex.split(command[-1])
    assert remote[-len(args) - 2 :] == [
        ".local/bin/train",
        *args[1:],
        "--resident",
        identifier,
    ]
    monkeypatch.setattr(sys, "argv", remote[-len(args) - 2 :])
    train.main()
    submit.assert_called_once_with(tmp_path, "laps-5-89", identifier)
    prepare.assert_not_called()
    execute.assert_not_called()

    # Bare Station invocation and mixed modes must never fall back to driving
    for flags in (
        [],
        ["--foreground"],
        ["--foreground", "--research"],
        ["--resident", ""],
        ["--resident", identifier, "--resident", "another"],
        ["--resident", identifier, "--foreground"],
        ["--resident", identifier, "--research"],
    ):
        monkeypatch.setattr(sys, "argv", [*args, *flags])
        with pytest.raises(SystemExit) as failure:
            train.main()
        assert failure.value.code == 2
    prepare.assert_not_called()
    execute.assert_not_called()
    submit.assert_called_once()
    path.unlink()
    for flags in (
        ["--foreground"],
        ["--foreground", "--research"],
        ["--resident", identifier, "--research"],
        ["--resident"],
        ["--resident", identifier, "--resident=another"],
    ):
        monkeypatch.setattr(sys, "argv", [*args, *flags])
        with pytest.raises(SystemExit):
            attend.main()
    monitor.assert_called_once()
    assert not path.exists()


@pytest.mark.parametrize(
    "args,key,rich",
    [
        (["lap", "--research"], "lap", True),
        (["laps", "5", "--research"], "laps-5", True),
        (["observe", "3"], "observe-3", False),
        (["observe", "3", "--research"], "observe-3", True),
    ],
)
def test_console_recording(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    args: list[str],
    key: str,
    rich: bool,
) -> None:
    from oasis_control.cli import attend

    monkeypatch.setenv("OASIS_STATION_DIR", str(tmp_path))
    monkeypatch.setattr(sys, "argv", ["train", *args, "--attended"])
    launch: Mock = Mock(side_effect=InterruptedError)
    monkeypatch.setattr(attend.subprocess, "Popen", launch)
    monkeypatch.setattr(attend, "identify", Mock(side_effect=AssertionError))
    monkeypatch.setattr(resident, "submit", Mock(side_effect=AssertionError))
    prepare: Mock = Mock(return_value={})
    execute: Mock = Mock(return_value={})
    monkeypatch.setattr(train, "prepare", prepare)
    monkeypatch.setattr(train, "execute", execute)
    with pytest.raises(InterruptedError):
        attend.main()
    remote: list[str] = shlex.split(launch.call_args.args[0][-1])
    monkeypatch.setattr(sys, "argv", remote[remote.index(".local/bin/train") :])
    train.main()
    prepare.assert_called_once_with(tmp_path, key)
    execute.assert_called_once_with(tmp_path, {}, rich)


@pytest.mark.parametrize("fault", ["none", "owner", "decision", "light"])
def test_local_renewals(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    folder: Path = tmp_path / "17"
    folder.mkdir()
    commands: list[Row] = []

    def owner(root: Path, request: Row, wait: Any = None) -> Row:
        assert wait is None and "attendance" not in request
        commands.append(request)
        if fault == "owner" and request["action"] == "renew":
            raise TimeoutError("client expired")
        return {
            "session": 17,
            "pending": len(commands) < 4,
            "phase": "run" if len(commands) < 3 else "withdrawal",
            "reason": "completed",
            "zero_ns": 100,
        }

    monkeypatch.setattr(train, "send", owner)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    drive: Any = Mock(legs=[{"kind": "depart"}], index=0)
    drive.step.return_value = {"index": 1}
    if fault == "decision":
        drive.step.side_effect = RuntimeError("client failed")
    light: Any = Mock()
    if fault == "light":
        light.side_effect = [None, RuntimeError("lost light")]
    msg: Row = {
        "action": "run",
        "session": 17,
        "plan": {"seconds": 10},
        "resident": "request",
    }
    if fault == "none":
        train.operate(tmp_path, msg, drive, None, light)
        assert [r["action"] for r in commands] == ["run", "renew", "renew", "status"]
        assert commands[1]["leg"] == "depart"
    else:
        with pytest.raises((RuntimeError, TimeoutError)):
            train.operate(tmp_path, msg, drive, None, light)
        assert commands[-2] == {"action": "stop", "failed": True, "session": 17}
        assert (folder / "failure.json").is_file()


def test_idempotence_and_recovery(tmp_path: Path) -> None:
    from oasis_control.cli.resident import Ticket
    from oasis_control.cli.resident import recover

    t: Ticket = Ticket(tmp_path, "run-1", "lap")
    assert t.create()
    original: Row = t.read()
    duplicate: Ticket = Ticket(tmp_path, "run-1", "lap")
    assert not duplicate.create() and duplicate.read() == original
    with pytest.raises(ValueError):
        Ticket(tmp_path, "run-1", "laps-5-89").create()
    with pytest.raises(ValueError):
        Ticket(tmp_path, "../bad", "lap")
    pending: Path = tmp_path / "operation.pending"
    pending.write_text('{"session":17,"reserved_s":258}')
    recover(tmp_path)
    assert pending.read_text() == '{"session":17,"reserved_s":258}'
    assert t.read()["outcome"] == t.read()["operation_outcome"] == "interrupted"
    assert t.read()["aux"]["result"] == "unverified"
    assert not duplicate.create()


@pytest.mark.parametrize("case", ["silent", "closed", "stale", "wrong", "accepted"])
def test_commit(tmp_path: Path, case: str) -> None:
    from oasis_control.cli.resident import confirm

    a, b = socket.socketpair()

    def console() -> None:
        with b:
            challenge: Row = json.loads(b.recv(2048))
            if case == "closed":
                return
            if case == "silent":
                time.sleep(0.3)
                return
            if case == "wrong":
                challenge["challenge"] = "other"
            b.sendall(
                json.dumps(
                    {
                        **challenge,
                        "stamp_ns": time.time_ns()
                        - (300_000_000 if case == "stale" else 0),
                    }
                ).encode()
                + b"\n"
            )
            b.recv(1024)

    th: Thread = Thread(target=console)
    th.start()
    with a:
        if case == "accepted":
            confirm(a, {"session": 17})
        else:
            with pytest.raises((OSError, RuntimeError, ValueError)):
                confirm(a, {"session": 17})
    th.join()


def test_process_owner_gate() -> None:
    from oasis_control.nodes.station_service import authorized

    assert not authorized(
        {"action": "run", "resident": "id", "foreground": True}, False, 53, 53
    )
    assert authorized({"action": "status"}, True, 53, 0)
    assert authorized({"action": "stop"}, True, 53, 0)
    for request in ({"action": "run", "resident": "key"}, {"action": "renew"}):
        assert authorized(request, True, 53, 53)
        assert not authorized(request, True, 53, 1)
        assert not authorized(request, True, 0, 0)
    assert not authorized({"action": "run", "recording": "operational"}, False, 53, 1)
    assert authorized(
        {"action": "run", "recording": "operational", "foreground": True}, False, 53, 1
    )
    assert authorized({"action": "renew"}, False, 53, 1)


def test_console_identity(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from oasis_control.cli.attend import identify

    monkeypatch.setenv("HOME", str(tmp_path))
    args: list[str] = ["laps", "5", "--pwm", "89", "--attended"]
    first, path = identify(args)
    assert path and path.is_file()
    assert identify(args) == (first, path)
    with pytest.raises(RuntimeError):
        identify(["lap", "--attended"])
    path.unlink()
    assert identify(args)[0] != first


def test_display_timeout_preserves_ticket(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    ticket: resident.Ticket = resident.Ticket(tmp_path, "again", "drive-102-0-0")
    assert ticket.create()
    record: Row = ticket.read()
    record.update(outcome="accepted")
    resident.durable(ticket.path, record)
    status: Mock = Mock(side_effect=TimeoutError())
    monkeypatch.setattr(resident, "send", status)

    def finish(delay: float) -> None:
        assert delay == 0.5
        record.update(outcome="failed")
        ticket.finish(record)

    monkeypatch.setattr(resident.time, "sleep", finish)
    with pytest.raises(SystemExit):
        resident.follow(tmp_path, "again")
    status.assert_called_once_with(tmp_path, {"action": "status"})
    first, final = map(json.loads, capsys.readouterr().out.splitlines())
    assert "unknown" in first["monitor"] and "live" not in first
    assert final == record and first["resident"] == record["resident"]


def test_station_query(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        resident,
        "send",
        lambda *args: {"session": 15, "phase": "run", "laps": [1], "leg": "flying"},
    )
    ticket: resident.Ticket = resident.Ticket(tmp_path, "again", "lap")
    assert ticket.create()
    record: Row = ticket.read()
    record.update(outcome="accepted")
    resident.durable(ticket.path, record)
    assert "live" not in resident.query(tmp_path, "again")
    record.update(session=15)
    resident.durable(ticket.path, record)
    assert resident.query(tmp_path, "again")["live"]["laps"] == [1]
    record.update(outcome="failed")
    ticket.finish(record)
    assert resident.query(tmp_path, None)["outcome"] == "failed"


@pytest.fixture
def admitted(monkeypatch: pytest.MonkeyPatch) -> Row:
    """Idle owner and matching preview before the console commits."""
    state: Row = {
        "generation": 5,
        "manual_owner": "",
        "estop": False,
        "autonomous": False,
        "pending": False,
        "plan": {"digest": "a" * 64},
        "stop_path": {"input_gid": "source"},
    }
    monkeypatch.setattr(train, "lookup", lambda *a: state["plan"]["digest"])
    monkeypatch.setattr(train, "prepare", lambda *a, **kw: state)
    monkeypatch.setattr(resident, "send", lambda *a: state)
    return state


def request(identifier: str, operation: str = "lap") -> Row:
    return {
        "resident": identifier,
        "operation": operation,
        "attended": True,
        "sent": time.monotonic(),
    }


def test_lost_result_cannot_book_twice(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, admitted: Row
) -> None:
    ticket: resident.Ticket = resident.Ticket(tmp_path, "unique", "lap")
    calls: list[Row] = []

    def booked(root: Path, s: Row, rich: bool, **kwargs: Any) -> Row:
        kwargs["commit"]({"reserved_s": 66})
        calls.append(s)
        admitted.update(session=ticket.read()["session"], reason="completed", laps=[])
        return {"timed_laps": 0, "parked_mm": 40}

    monkeypatch.setattr(train, "execute", booked)
    monkeypatch.setattr(train, "withdrawn", lambda *a: None)
    monkeypatch.setattr(resident, "lighting", lambda record: nullcontext(lambda: None))
    a, b = socket.socketpair()
    command: Row = request("unique")
    worker: Thread = Thread(target=resident.run_request, args=(tmp_path, a, command))
    worker.start()
    with b:
        challenge: Row = resident.read_line(b, 2)
        resident.write_line(b, {**challenge, "stamp_ns": time.time_ns()})
        worker.join(3)
        # Drop the reply unread. The console never saw acceptance.
    assert not worker.is_alive()
    c, d = socket.socketpair()
    with c, d:
        resident.run_request(tmp_path, c, command)
        assert resident.read_line(d, 1) == ticket.read()
    assert len(calls) == 1 and ticket.read()["outcome"] == "completed"


def test_prior_reservation_blocks_before_light(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    manifest: Path = tmp_path / "routes.json"
    manifest.write_text("{}")
    manifest.chmod(0o400)
    monkeypatch.setenv("OASIS_TRAIN_ROUTES", str(manifest))
    prior: Path = tmp_path / "operation.pending"
    prior.write_bytes(b'{"session":1798033466093967672,"reserved_s":258}')
    light: Mock = Mock(side_effect=AssertionError)
    monkeypatch.setattr(resident, "lighting", light)
    a, b = socket.socketpair()
    with a, b:
        resident.run_request(tmp_path, a, request("test"))
        result: Row = resident.read_line(b, 1)
    assert result["outcome"] == "refused" and "previous operation" in result["failure"]
    assert (
        not light.called
        and json.loads(prior.read_bytes())["session"] == 1798033466093967672
    )


def aux_pipe(
    monkeypatch: pytest.MonkeyPatch, outcome: str, duration: str = "600"
) -> None:
    """Exercise the local helper protocol over pipes without ROS or SSH."""
    popen = subprocess.Popen

    def helper(command: list[str], **kwargs: Any) -> subprocess.Popen[bytes]:
        assert command[-4:] == ["hold", "--station", "--seconds", duration]
        assert command[-5].endswith("/.local/bin/oasis-train-aux")
        assert "ssh" not in command
        start: str = "already on" if outcome == "owned" else "turned on"
        end: str = {
            "owned": "unknown",
            "unverified": "unknown",
            "changed": "Aux preserved on since 2026-12-23T15:27:00+00:00",
        }.get(outcome, "Aux restored off")
        code: str = (
            f"print('Aux ready ({start}). Enter to release',flush=True);input();"
        )
        code += (
            "import sys;sys.exit('Train lighting failed: SetPlug unavailable')"
            if outcome == "unavailable"
            else f"print({end!r})"
        )
        return popen([sys.executable, "-c", code], **kwargs)

    monkeypatch.setattr(resident.subprocess, "Popen", helper)
    monkeypatch.setattr(time, "sleep", lambda _: None)


def test_lit_drive(monkeypatch: pytest.MonkeyPatch) -> None:
    aux_pipe(monkeypatch, "owned", "3600")
    evidence: Row = {"drive": {"pwm": 118}, "max_s": 3420}
    with resident.lighting(evidence) as check:
        check()
    assert evidence["aux"]["result"] == "already_on"
    assert "aux_off" not in evidence


def test_drive_lighting(monkeypatch: pytest.MonkeyPatch) -> None:
    aux_pipe(monkeypatch, "released", "3600")
    evidence: Row = {"max_s": 3420}
    with resident.lighting(evidence) as check:
        check()
    assert evidence["aux_off"]


@pytest.mark.parametrize(
    "outcome", ["released", "fault", "unverified", "owned", "changed"]
)
def test_aux_contract(monkeypatch: pytest.MonkeyPatch, outcome: str) -> None:
    aux_pipe(monkeypatch, outcome)
    evidence: Row = {}
    if outcome in ("changed", "released"):
        with resident.lighting(evidence) as check:
            check()
        if outcome == "changed":
            assert evidence["aux"]["result"] == "state_changed"
            assert "aux_off" not in evidence
        else:
            assert evidence["aux"]["result"] == "restored_off" and evidence["aux_off"]
    elif outcome == "fault":
        with pytest.raises(ValueError):
            with resident.lighting(evidence):
                raise ValueError("early failure")
    else:
        with pytest.raises(RuntimeError):
            with resident.lighting(evidence):
                assert outcome != "owned"


def test_primary_failure_survives_lost_owner(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, admitted: Row
) -> None:
    def fail(*args: Any, **kwargs: Any) -> None:
        kwargs["commit"]({"reserved_s": 258})
        raise RuntimeError("Owner journal stalled")

    monkeypatch.setattr(train, "execute", fail)
    monkeypatch.setattr(resident, "confirm", lambda *a: None)
    monkeypatch.setattr(resident, "lighting", lambda record: nullcontext(lambda: None))
    monkeypatch.setattr(
        resident, "send", Mock(side_effect=[admitted, TimeoutError("no reply")])
    )
    a, b = socket.socketpair()
    with a, b:
        resident.run_request(tmp_path, a, request("journal", "laps-5-89"))
    result: Row = resident.query(tmp_path, "journal")
    assert result["outcome"] == "failed" and not result.get("withdrawn")
    assert result["failure"] == "RuntimeError('Owner journal stalled')"
    assert "no reply" in result["notes"][0]


@pytest.mark.parametrize("route", ["park", "trip", "cancel", "reject"])
@pytest.mark.parametrize("restored", [True, False])
def test_independent_light_result(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    admitted: Row,
    route: str,
    restored: bool,
) -> None:
    """A real child pipe closes even while the owner's error propagates."""

    aux_pipe(monkeypatch, "released" if restored else "unavailable")

    def execute(*args: Any, **kwargs: Any) -> Row:
        kwargs["commit"]({"reserved_s": 66})
        admitted.update(session=kwargs["resident"]["session"], reason=route)
        if route != "park":
            raise ValueError(route)
        return {"parked_mm": 40}

    monkeypatch.setattr(train, "execute", execute)
    if route == "reject":
        monkeypatch.setattr(train, "prepare", Mock(side_effect=ValueError("reject")))
    monkeypatch.setattr(train, "withdrawn", lambda *a: None)
    monkeypatch.setattr(resident, "confirm", lambda *a: None)
    a, b = socket.socketpair()
    with a, b:
        resident.run_request(tmp_path, a, request("aux"))
    result: Row = resident.query(tmp_path, "aux")
    assert result["aux"]["result"] == ("restored_off" if restored else "unverified")
    if not restored:
        assert "SetPlug unavailable" in result["aux"]["detail"]
    if route == "park":
        assert result["parked_mm"] == 40 and result["operation_outcome"] == "completed"
    else:
        assert result["failure"] == repr(ValueError(route))
    assert bool(result.get("withdrawn")) == (route != "reject")


@pytest.mark.parametrize(
    "codes,expected,retained",
    [
        ([0], 1, False),
        ([75, 0], 1, False),
        ([75, 75, 0], 1, False),
        ([75, 75, 75], 75, True),
        ([1], 1, True),
        ([75, 255], 255, True),
    ],
)
def test_drive_close(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    codes: list[int],
    expected: int,
    retained: bool,
) -> None:
    """A busy release after a trip can only repeat closure of this ID."""
    from oasis_control.cli import attend

    monkeypatch.setenv("HOME", str(tmp_path))
    identifier, path = attend.identify(["drive", "--voltage", "5.5", "--attended"])
    record: Row = {
        "resident": identifier,
        "closed_ns": 50,
        "outcome": "failed",
        "withdrawn": True,
        "booking": "archived",
        "owner": {
            "protected": True,
            "estop": True,
            "reason": "Progress or exposure deadline",
            "lap_count": 6,
        },
    }
    command: list[str] = [
        sys.executable,
        "-IBS",
        "-c",
        f"print({json.dumps(record)!r}); raise SystemExit(1)",
    ]
    result: Mock = Mock(
        side_effect=[
            subprocess.CalledProcessError(code, "close") if code else None
            for code in codes
        ]
    )
    monkeypatch.setattr(attend, "coordinate", result)
    monkeypatch.setattr(attend.time, "sleep", Mock())
    with pytest.raises(SystemExit) as exit_status:
        attend.monitor(command, identifier, path)
    assert exit_status.value.code == expected
    assert [c.args for c in result.call_args_list] == [("close", identifier)] * len(
        codes
    )
    assert path.exists() == retained
    output = capsys.readouterr()
    assert json.loads(output.out) == record
    assert "Progress or exposure deadline" in output.err
    assert "6 laps" in output.err and "E-stop" in output.err
    assert ("train.sh attach" in output.err) == retained


def test_drive_stop_reason(capsys: pytest.CaptureFixture[str]) -> None:
    """A normal stop also needs a visible cause in the concise console."""
    from oasis_control.cli import attend

    key: str = "b" * 32
    live: Row = {"resident": key, "live": {"leg": "cruise", "lap_count": 1}}
    ticket: Row = {
        "resident": key,
        "closed_ns": 100,
        "outcome": "completed",
        "stopped": "operator cancellation",
        "withdrawn": True,
        "owner": {"protected": False, "owner_accepted": True, "positive_pwm": True},
    }
    with pytest.raises(SystemExit) as status:
        attend.monitor(
            [
                sys.executable,
                "-IBS",
                "-c",
                f"print({json.dumps(live)!r}); print({json.dumps(ticket)!r})",
            ],
            key,
            None,
            {"ready": True},
        )
    assert status.value.code == 0
    output = capsys.readouterr()
    assert "1 lap" in output.out and "1 laps" not in output.out
    assert output.err.index("operator cancellation") < output.err.index("zero verified")
    assert "Protective stop" not in output.err and "failed" not in output.err


def test_monitor_missing_withdrawal(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from oasis_control.cli import attend

    monkeypatch.setenv("HOME", str(tmp_path))
    key, path = attend.identify(["drive", "--voltage", "4.8", "--attended"])
    ticket: Row = {
        "resident": key,
        "closed_ns": 10,
        "outcome": "failed",
        "booking": "unresolved",
    }
    release: Mock = Mock()
    monkeypatch.setattr(attend, "finish_request", release)
    with pytest.raises(SystemExit):
        attend.monitor(
            [
                sys.executable,
                "-IBS",
                "-c",
                f"print({json.dumps(ticket)!r});raise SystemExit(1)",
            ],
            key,
            path,
        )
    assert path.exists() and "retained" in capsys.readouterr().err
    release.assert_not_called()


def test_close_changed_request(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from oasis_control.cli import attend

    monkeypatch.setenv("HOME", str(tmp_path))
    identifier, path = attend.identify(["drive", "--pwm", "118", "--attended"])

    def conflict(action: str, key: str) -> None:
        path.write_text(json.dumps({"key": "other", "args": ["drive"]}))
        raise subprocess.CalledProcessError(75, "close")

    coordinator: Mock = Mock(side_effect=conflict)
    monkeypatch.setattr(attend, "coordinate", coordinator)
    monkeypatch.setattr(attend.time, "sleep", Mock())
    attend.finish_request(path, identifier)
    coordinator.assert_called_once_with("close", identifier)
    assert json.loads(path.read_bytes())["key"] == "other"


@pytest.mark.parametrize(
    "case",
    [
        "stop",
        "park",
        "live",
        "different",
        "protected",
        "estop",
        "ambiguous",
        "unverified",
        "expired",
        "lost",
        "raced",
        "failed_release",
        "blocked",
    ],
)
def test_new_drive_after_monitor_loss(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: str
) -> None:
    from oasis_control.cli import attend

    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    (tmp_path / "train-tools").mkdir()
    (tmp_path / "train-tools/fleet.py").touch()
    old, path = attend.identify(["drive", "--voltage", "5", "--attended"])
    args = ["drive", "--voltage", "5.5", "--attended"]
    monkeypatch.setattr(sys, "argv", ["train.sh", *args])
    reason = {"park": "completed", "expired": "cruise expired"}.get(
        case, "operator cancellation"
    )
    ticket: Row = {
        "resident": "other" if case == "different" else old,
        "operation": "drive-106-0-0",
        "outcome": "completed",
        "operation_outcome": "completed",
        "stage": "accepted" if case == "live" else "closed",
        "closed_ns": 2**63 if case == "raced" else time.time_ns() - 1,
        "stopped": None if case == "park" else reason,
        "parked_mm": 0.0 if case == "park" else None,
        "booking": "unresolved" if case == "ambiguous" else "archived",
        "withdrawn": case != "unverified",
        "owner": {
            "reason": reason,
            "protected": case == "protected",
            "estop": case == "estop",
        },
    }
    reads = Mock(
        side_effect=[
            (
                subprocess.TimeoutExpired("ssh", 15)
                if case == "lost"
                else json.dumps(ticket)
            ),
            json.dumps({"ready": case != "blocked"}),
        ]
    )
    monkeypatch.setattr(attend.subprocess, "check_output", reads)
    guard = Mock()
    if case == "failed_release":
        guard.side_effect = subprocess.CalledProcessError(1, "close")
    monkeypatch.setattr(attend, "coordinate", guard)
    launch = Mock()
    monkeypatch.setattr(attend, "monitor", launch)
    if case in ("stop", "park"):
        attend.main()
        launch.assert_called_once()
        _, fresh, saved, _ = launch.call_args.args
        assert fresh != old and saved == path
        assert json.loads(path.read_bytes()) == {"key": fresh, "args": args}
        assert [c.args for c in guard.call_args_list] == [
            ("close", old),
            ("claim", fresh),
            ("check", fresh),
        ]
    else:
        with pytest.raises(SystemExit):
            attend.main()
        launch.assert_not_called()
        if case in ("blocked", "failed_release"):
            guard.assert_called_once_with("close", old)
        else:
            guard.assert_not_called()
        if case == "blocked":
            assert not path.exists()
        else:
            assert json.loads(path.read_bytes())["key"] == old
    queries = [shlex.split(c.args[0][-1]) for c in reads.call_args_list]
    assert queries[0][-1] == "last"
    if case in ("stop", "park", "blocked"):
        assert queries[1][-3:] == ["preview-drive", "--voltage", "5.5"]
    else:
        assert len(queries) == 1


def test_drive_display() -> None:
    from oasis_control.cli.attend import drive_status

    state: Row = {
        "phase": "run",
        "leg": "hold",
        "programmed": 68,
        "volts": 3.19,
        "elapsed_s": 12.5,
        "motion": [110, 9],
        "camera_live": True,
    }
    assert "movement confirmed" in drive_status(state)
    assert "m/s" not in drive_status(state)
    state.update(
        leg="cruise",
        programmed=106,
        volts=4.982,
        elapsed_s=42.3,
        lap_count=1,
        laps=[{"duration_ns": 16000000000}],
        speed_m_s=0.61933,
        camera_live=False,
        diagnostic_loss=5,
        diagnostics={"dropped": 2, "failed": 1},
    )
    display: str = drive_status(state)
    for part in (
        "PWM 106",
        "4.982 V",
        "42.3 s",
        "1 lap",
        "0.619 m/s",
        "camera unavailable",
        "5 lost",
        "2 dropped, 1 failed",
    ):
        assert part in display
