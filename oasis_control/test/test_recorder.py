# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise recording admission without the equipment, SSH or ROS."""
from __future__ import annotations

import gzip
import hashlib
import json
import os
import shlex
import socket
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.cli import record_v3


KEY = "1" * 32
DIGEST = "2" * 64


@pytest.mark.parametrize("duration", [5, 360, 695])
def test_relay_argv(duration: int) -> None:
    script = "print('pass through')\n"
    args = record_v3.relay_command(KEY, duration, script)
    remote = shlex.split(args[-1])
    assert remote[remote.index("--train-owner") + 1] == KEY
    assert shlex.split(remote[-1])[-4:] == ["-uB", "-c", script, str(duration)]


def test_evidence_match(tmp_path: Path) -> None:
    fake = Mock()
    fake.poll.return_value = None
    fake.stdout = [f"{i} 123 query 5\n".encode() for i in range(1, 49)]
    t = record_v3.Trace(tmp_path)
    assert t.check("prepare", fake) is None
    t.receive(fake)
    assert gzip.open(tmp_path / "v3.txt.gz", "rb").readlines() == fake.stdout
    now = time.monotonic_ns()
    topics = "track observation v3 status evidence lagged motion survey".split()

    def progress(n: int, age: int = 0) -> None:
        (tmp_path / "progress.json").write_text(
            json.dumps(
                {
                    "monotonic_ns": now - age,
                    "pid": os.getpid(),
                    "counts": {"survey": 1},
                    "publishers": dict.fromkeys(topics, 1),
                    "steady": dict.fromkeys(topics, now),
                    "v3": [n, hashlib.sha256(fake.stdout[n - 1].strip()).hexdigest()],
                }
            )
        )

    progress(40, 500000000)
    assert t.check("prepare", fake) is None
    progress(40)
    assert t.check("prepare", fake)
    assert t.check("confirm", fake) is None
    progress(42)
    assert t.check("confirm", fake)
    fake.stdout[-1] = b"different"
    progress(48)
    with pytest.raises(ValueError, match="Conflicting"):
        t.check("confirm", fake)
    fake.poll.return_value = 1
    with pytest.raises(RuntimeError, match="exited"):
        t.check("confirm", fake)


def test_socket_identity(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    path = Path("s")
    with socket.socket(
        socket.AF_UNIX, socket.SOCK_STREAM
    ) as server, ThreadPoolExecutor(1) as pool:
        server.bind(str(path))
        server.listen()
        server.settimeout(2.0)

        def answer(alter: bool) -> None:
            conn, _ = server.accept()
            with conn:
                msg, key = record_v3.request(conn, "prepare", DIGEST)
                assert key == KEY
                conn.sendall(
                    b"ready " + (msg.replace(KEY.encode(), b"x") if alter else msg)
                )

        bad = pool.submit(answer, True)
        with pytest.raises(RuntimeError, match="Recorder"):
            attend.recorder_ready(path, KEY, DIGEST, "prepare")
        bad.result()
        good = pool.submit(answer, False)
        attend.recorder_ready(path, KEY, DIGEST, "prepare")
        good.result()


def test_no_dispatch_on_missing_recorder(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    profile = tmp_path / "p"
    profile.write_text("{}")
    tools = tmp_path / "train-tools"
    tools.mkdir()
    (tools / "fleet.py").touch()
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "train",
            "program",
            str(profile),
            "--attended",
            "--retain-claim",
            "--recorder-socket",
            "missing",
        ],
    )
    monkeypatch.setattr(
        attend,
        "station_read",
        Mock(
            return_value={
                "ready": True,
                "digest": DIGEST,
                "peak": 90,
                "max_s": 180,
                "program": True,
                "finish": "park",
            }
        ),
    )
    calls = Mock()
    monitor = Mock()
    monkeypatch.setattr(attend, "coordinate", calls)
    monkeypatch.setattr(attend, "monitor", monitor)
    with pytest.raises(SystemExit, match="Preflight failed"):
        attend.main()
    assert [c.args[0] for c in calls.call_args_list] == ["claim", "check", "cancel"]
    monitor.assert_not_called()
    assert not (tmp_path / ".local/state/oasis/train-console/outstanding.json").exists()


def test_confirm_failure_never_returns_challenge(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    monkeypatch.chdir(tmp_path)
    evidence = tmp_path / "received"
    command = [
        sys.executable,
        "-c",
        "import json,sys;print(json.dumps(dict(challenge='ask',resident=sys.argv[1],generation=1,digest=sys.argv[2],operation='test')),flush=True);open(sys.argv[3],'wb').write(sys.stdin.buffer.read())",
        KEY,
        DIGEST,
        str(evidence),
    ]
    with pytest.raises(FileNotFoundError):
        attend.monitor(
            command,
            KEY,
            None,
            {"generation": 1, "digest": DIGEST, "operation": "test"},
            Path("missing"),
        )
    assert evidence.read_bytes() == b""


@pytest.mark.parametrize("reverse", [True, False])
def test_recorded_pulse_requires_live_witness(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, reverse: bool
) -> None:
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    tools = tmp_path / "train-tools"
    tools.mkdir()
    (tools / "fleet.py").touch()
    args = "train drive --attended --pwm 59 --pulse-ms 150 --commissioning".split()
    if reverse:
        args.append("--reverse")
    monkeypatch.setattr(sys, "argv", args)
    monkeypatch.delenv("OASIS_TRAIN_SPEED_RECORDER", raising=False)
    preview = {
        "ready": True,
        "digest": DIGEST,
        "pwm": 59,
        "direction": "reverse" if reverse else "forward",
        "trial": True,
        "pulse_ms": 150,
        "withdraw_clock": "monotonic_ns",
        "feasibility": {"status": "conditional"},
    }
    monkeypatch.setattr(attend, "station_read", Mock(return_value=preview))
    claims, monitor = Mock(), Mock()
    monkeypatch.setattr(attend, "coordinate", claims)
    monkeypatch.setattr(attend, "monitor", monitor)
    monkeypatch.setenv("OASIS_TRAIN_PULSE_RECORDER", "")
    with pytest.raises(SystemExit, match="one commissioning"):
        attend.main()
    claims.assert_not_called()
    monkeypatch.setenv("OASIS_TRAIN_PULSE_RECORDER", "no-such-witness")
    with pytest.raises(SystemExit, match="Preflight failed"):
        attend.main()
    assert [c.args[0] for c in claims.call_args_list] == ["claim", "check", "cancel"]
    monitor.assert_not_called()
    assert not (tmp_path / ".local/state/oasis/train-console/outstanding.json").exists()


def test_pulse_window(tmp_path: Path) -> None:
    t = record_v3.Trace(tmp_path, pulse=True)
    fake = Mock()
    fake.poll.return_value = None
    fake.stdout = [f"{i} 123 query 5\n".encode() for i in range(1, 49)]
    t.receive(fake)
    now = time.monotonic_ns()
    topics = "track observation v3 status evidence lagged motion survey".split()
    first = dict.fromkeys(topics, now - 3_000_000_000)
    current = tmp_path / "progress.json"
    progress = {
        "monotonic_ns": now,
        "pid": os.getpid(),
        "counts": {"survey": 1},
        "publishers": dict.fromkeys(topics, 1),
        "steady": dict.fromkeys(topics, now),
        "first": first,
        "issues": 0,
        "v3": [40, hashlib.sha256(fake.stdout[39].strip()).hexdigest()],
    }
    current.write_text(json.dumps(progress))
    assert t.check("prepare", fake) is None
    t.first_rx = now - 3_000_000_000
    first["observation"] = now - 1_999_999_999
    current.write_text(json.dumps(progress))
    assert t.check("prepare", fake) is None
    first["observation"] -= 1
    current.write_text(json.dumps(progress))
    proof = t.check("prepare", fake)
    assert proof and proof["common"] == 40
    progress["issues"] = 1
    progress["v3"] = [48, hashlib.sha256(fake.stdout[47].strip()).hexdigest()]
    current.write_text(json.dumps(progress))
    assert t.check("confirm", fake) is None
    progress["relay_check_required"] = 1
    current.write_text(json.dumps(progress))
    t.gaps = 1
    with pytest.raises(RuntimeError, match="Discontinuous"):
        t.check("confirm", fake)
    t.gaps = 0
    final = t.check("confirm", fake)
    assert final and final["common"] == 48 and final["mac_gaps_to_check"] == 1
