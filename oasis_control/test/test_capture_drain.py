################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


import json
import socket
from pathlib import Path
from threading import Event
from threading import Thread
from typing import Any

import pytest

from oasis_control.nodes.station_capture import record
from oasis_control.nodes.station_capture import send
from oasis_drivers.audio.drain import Drain


def test_bounded_fifo() -> None:
    entered: Event = Event()
    clear: Event = Event()
    result: list[int] = []

    def slow(n: int) -> None:
        entered.set()
        clear.wait(1)
        result.append(n)

    with Drain(slow, 2) as q:
        q.offer(1)
        assert entered.wait(1)
        q.offer(2)
        q.offer(3)
        with pytest.raises(BufferError):
            q.offer(4)
        clear.set()
    assert result == [1, 2, 3] and q.peak == 2 and q.written == 3


def test_write_failure() -> None:
    def fail(n: int) -> None:
        raise OSError("storage")

    with pytest.raises(OSError, match="storage"):
        with Drain(fail, 1) as q:
            q.offer(1)


def test_slow_commit(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import time

    entered: Event = Event()
    release: Event = Event()

    def stall(fd: int) -> None:
        entered.set()
        release.wait(3)

    monkeypatch.setattr("oasis_control.nodes.station_capture.os.fsync", stall)
    a, b = socket.socketpair(type=socket.SOCK_DGRAM)
    path: Path = tmp_path / "trace.jsonl"
    task: Thread = Thread(target=record, args=(b, path, time.monotonic() + 5, True))
    task.start()
    try:
        for seq in range(60):
            assert send(a, {"session": 1, "seq": seq, "pad": "x" * 1500})
            if not seq:
                assert entered.wait(1)
            time.sleep(0.005)
        a.send(b"")
    finally:
        release.set()
        task.join(7)
        a.close()
        b.close()
    rows: list[dict[str, Any]] = list(map(json.loads, path.read_text().splitlines()))
    assert [r["seq"] for r in rows] == list(range(60))
    assert not task.is_alive()


def test_unread_levels_do_not_delay_capture(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import time

    from oasis_control.nodes import station_capture

    completed: Event = Event()

    def blocked(pipe: socket.socket, session: Path, seconds: int, stop: Event) -> None:
        # Fill the return socket and leave every level unread
        for _ in range(3):
            if not send(pipe, {"level": "x" * 1000}):
                break
        if pipe.gettimeout() == 0:
            completed.set()

    monkeypatch.setattr(station_capture, "microphone", blocked)
    a, b = socket.socketpair(type=socket.SOCK_DGRAM)
    with a, b:
        b.setblocking(False)
        while send(b, {"level": "x" * 1000}):
            pass
        a.send(b'{"audio_start":1,"seconds":1}')
        a.send(b"")
        record(b, tmp_path / "levels", time.monotonic() + 1, True)
        assert completed.is_set()
