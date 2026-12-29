################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Inspect, observe, cancel or attend one finite, forward electrical plan."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path
from threading import Event
from threading import Thread
from typing import Any

from oasis_control.train.experiment import DISPATCH
from oasis_control.train.experiment import LEASE
from oasis_control.train.experiment import MAX_SECONDS
from oasis_control.train.failures import Cleanup


Row = dict[str, Any]


def capture_directory(root: Path) -> Path:
    """Keep bulk client recording and reply sockets on optional local storage."""
    directory: Path = Path(os.environ.get("OASIS_CAPTURE_DIR", str(root)))
    if directory != root:
        info: os.stat_result = directory.stat()
        if (
            not directory.is_absolute()
            or directory.is_symlink()
            or not directory.is_dir()
            or info.st_uid != os.getuid()
            or info.st_mode & 0o077
        ):
            raise PermissionError("Expected a private capture directory")
    return directory


def send(
    root: Path, request: Row, wait: Callable[[socket.socket], None] | None = None
) -> Row:
    with ExitStack() as stack, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
        if sys.platform == "linux":
            # Linux autobind gives every exchange an independent reply address
            s.bind("")
        else:
            tmp: str = stack.enter_context(
                tempfile.TemporaryDirectory(dir=capture_directory(root))
            )
            s.bind(tmp + "/r")
        s.settimeout(1)
        s.connect(str(root / "control.sock"))
        request["sent"] = time.monotonic()
        # Local bound only. Never rely on a remote echo of the client clock
        packet: bytes = json.dumps(request, allow_nan=False).encode()
        run_ns: int = time.time_ns() if request.get("action") == "run" else 0
        s.send(packet)
        if wait is not None:
            wait(s)
        data: bytes = s.recv(65536)
        received_ns: int = time.time_ns()
        result: Row = json.loads(data)
        if "preview_wire" in result and "source_evidence" in result:
            result["source_evidence"].update(
                result.pop("preview_wire"),
                socket_receipt_ns=received_ns,
                client_decoded_ns=time.time_ns(),
                client_mono_ns=time.monotonic_ns(),
            )
        if "delivery" in result:
            result["delivery"].update(receive_ns=received_ns, decoded_ns=time.time_ns())
        if result.get("error"):
            raise RuntimeError(result["error"])
        if run_ns:
            result["client_run_ns"] = run_ns
        return result


def ready(msg: Row, state: Row, stamp: float, now: float, earliest: float) -> bool:
    """Keep discovery passive and reject interrupted supervision before entry."""
    if msg["action"] == "run" and (
        state["generation"] != msg["generation"]
        or not state["supervisor"]
        or state["supervisor"] != msg["supervisor"]
        or not state["endpoint"]
        or state["pending"]
        or state["manual_owner"]
        or state["autonomous"]
        or state["estop"]
        or state["fault"]
        or state["duty"]
        or state["programmed"] != 0
    ):
        raise RuntimeError("Station unavailable during recorder discovery")
    return now >= earliest and 0 <= now - stamp < 0.18


def heartbeat(channel: socket.socket, previous: int) -> int:
    """Drain native monotonic ns. Receiving delayed data never refreshes it."""
    while True:
        try:
            data: bytes = channel.recv(9)
        except BlockingIOError:
            return previous
        if len(data) != 8:
            raise RuntimeError("Malformed recorder heartbeat")
        stamp: int = struct.unpack("=q", data)[0]
        if not previous < stamp <= time.monotonic_ns():
            raise RuntimeError("Invalid recorder clock")
        previous = stamp


def capture(
    root: Path,
    reader: Path,
    msg: Row,
    decide: Callable[[Row, int], Row] | None = None,
    attend: Callable[[], None] | None = None,
) -> None:
    from oasis_drivers.cli.record_microphone import record

    duration: int = math.ceil(
        msg["plan"]["seconds"] if msg["action"] == "run" else msg["seconds"]
    )
    if not 1 <= duration <= MAX_SECONDS:
        raise ValueError("Invalid capture duration")
    if msg["action"] == "run" and "route" in msg["plan"]["request"]:
        if decide is None:
            raise ValueError("Event route requires a local decision client")
        msg["mode"] = "event"
    sid: int = msg.get("session", time.time_ns())
    msg.update(session=sid)
    path: Path = capture_directory(root) / str(sid)
    owner: Path = root / str(sid)
    owner.mkdir(mode=0o700)
    if path != owner:
        path.mkdir(mode=0o700)
        print(f"Owner journal: {owner}", flush=True)
    print(path, flush=True)
    raw: Path = path / "raw"
    stop: Event = Event()
    audio: int = 0
    failures: list[str] = []

    def block(stamp: int, data: bytes) -> bool:
        nonlocal audio
        audio = time.monotonic_ns()
        return not stop.is_set()

    def mic() -> None:
        try:
            record(path, duration + 40, block)
        except BaseException as exc:
            failures.append(repr(exc))

    worker: Thread = Thread(target=mic, daemon=True)

    native: int = 0

    def beat() -> float:
        nonlocal native
        if proc.poll() is not None or failures:
            raise RuntimeError(f"Recording failed {failures}")
        native = heartbeat(rx, native)
        return min(native, audio) / 1e9

    started: bool = False
    done: bool = False
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx, (path / "events.jsonl").open("x", buffering=1) as log, (
        path / "reader.log"
    ).open("x") as output:
        rx.setblocking(False)

        def event(payload: Row) -> None:
            print(
                json.dumps(
                    {"wall_ns": time.time_ns(), "clock": time.monotonic(), **payload}
                ),
                file=log,
            )

        event({"request": msg})
        proc: subprocess.Popen[bytes] = subprocess.Popen(
            [str(reader), str(raw), str(duration + 45), str(tx.fileno())],
            pass_fds=(tx.fileno(),),
            stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            tx.close()
            worker.start()
            start: float = time.monotonic()
            earliest: float = start + msg["pre_roll_s"]
            end: float = start + 30
            while True:
                if attend:
                    attend()
                state: Row = {}
                if msg["action"] == "run":
                    state = send(root, {"action": "status"})
                    event({"discovery": state})
                stamp: float = beat()
                now: float = time.monotonic()
                if now >= end:
                    raise TimeoutError("Native recorder discovery")
                if ready(msg, state, stamp, now, earliest):
                    break
                if not state:
                    time.sleep(0.05)
            if attend:
                attend()
            msg["reader"] = stamp
            started = True
            state = send(root, msg)
            end = time.monotonic() + duration + 10
            while True:
                event({"state": state, "native_ns": native, "audio_ns": audio})
                if state.get("session") != sid:
                    raise RuntimeError("Wrong session")
                if not state["pending"]:
                    done = True
                    print(json.dumps(state), flush=True)
                    break
                if time.monotonic() >= end:
                    raise TimeoutError("Experiment timeout")
                if state["phase"] == "withdrawal" and state.get("protected"):
                    print(state["reason"], flush=True)
                stamp = beat()
                now = time.monotonic()
                if not 0 <= now - stamp < LEASE:
                    raise RuntimeError(
                        f"Stale recorder {stamp} at {now}, native {native} ns, audio {audio} ns"
                    )
                extra: Row = {}
                if decide and state["phase"] == "run":
                    wall: int = time.time_ns()
                    extra = decide(state, wall)
                    event({"decision": extra, "decision_ns": wall})
                    if time.monotonic() - now >= DISPATCH:
                        raise TimeoutError("Late decision")
                if attend:
                    attend()
                state = send(
                    root, {**extra, "action": "renew", "session": sid, "reader": stamp}
                )
            if not state.get("zero_ns") or state.get("reason") not in (
                "completed",
                "observed",
            ):
                raise RuntimeError(
                    f"Incomplete sequence or unverified withdrawal: {state.get('reason')}"
                )
        finally:
            cleanup: Cleanup = Cleanup()
            if started and not done:
                with cleanup.attempt("withdrawal"):
                    result: Row = send(
                        root, {"action": "stop", "failed": True, "session": sid}
                    )
                    event({"stop": result, "native_ns": native, "audio_ns": audio})
                with cleanup.attempt("withdrawal evidence"):
                    time.sleep(1.2)
                    after: Row = send(root, {"action": "status"})
                    event({"after": after})
                    if (
                        after.get("session") != sid
                        or after.get("pending")
                        or not after.get("zero_ns")
                    ):
                        raise RuntimeError("Withdrawal unverified")
            stop.set()
            with cleanup.attempt("native end"):
                if raw.exists():
                    (raw / "end").touch()
            with cleanup.attempt("microphone drain"):
                if worker.ident is not None:
                    worker.join(6)
            with cleanup.attempt("reader drain"):
                proc.wait(timeout=8)
            if proc.returncode is None:
                with cleanup.attempt("reader termination"):
                    proc.terminate()
                    proc.wait(timeout=5)
            if proc.returncode is None:
                with cleanup.attempt("reader kill"):
                    proc.kill()
                    proc.wait(timeout=1)
            with cleanup.attempt("recording integrity"):
                if proc.returncode != 0 or worker.is_alive() or failures:
                    raise RuntimeError(
                        f"Incomplete recording: reader exit {proc.returncode}, "
                        f"audio {failures}, closed {not worker.is_alive()}"
                    )
            with cleanup.attempt("closure log"):
                event(
                    {
                        "failure": (
                            repr(cleanup.original)
                            if cleanup.original is not None
                            else None
                        ),
                        "cleanup": [
                            [label, repr(exc)] for label, exc in cleanup.errors
                        ],
                        "reader_exit": proc.returncode,
                        "audio_error": failures,
                        "closed": not worker.is_alive(),
                    }
                )
            cleanup.finish()


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action", choices=("status", "preview", "observe", "run", "stop")
    )
    parser.add_argument("--plan", help="SHA-256 of the reviewed local JSON sequence")
    parser.add_argument(
        "--pre-roll",
        type=float,
        default=0.0,
        help="Minimum passive recorder startup in seconds within discovery",
    )
    parser.add_argument("--seconds", type=int, default=20)
    parser.add_argument(
        "--clear",
        help="Exact topology from preview, with inspection complete, live attendance and B ready",
    )
    args: argparse.Namespace = parser.parse_args()
    root: Path = Path(os.environ["OASIS_STATION_DIR"])
    msg: Row = {"action": args.action}
    if args.action in ("preview", "run"):
        if not args.plan:
            parser.error("Specify a staged plan digest")
        msg["digest"] = args.plan
        if args.action == "run":
            state: Row = send(root, {**msg, "action": "preview"})
            print(json.dumps(state, indent=2), flush=True)
            if state["plan"]["issues"] or args.clear != state["plan"]["topology"]:
                parser.error(
                    "Resolve preview restrictions and obtain fresh attended clearance"
                )
            msg.update(
                plan=state["plan"],
                clear=args.clear,
                generation=state["generation"],
                supervisor=state["supervisor"],
            )
    if args.action == "observe":
        if not 1 <= args.seconds <= MAX_SECONDS:
            parser.error(f"Observation range 1–{MAX_SECONDS} s")
        msg.update(seconds=args.seconds)
    if args.action in ("run", "observe"):
        if not 0 <= args.pre_roll < 30:
            parser.error("Pre-roll must fit within the 30 s discovery window")
        msg["pre_roll_s"] = args.pre_roll
        print(f"Passive recorder lead-in: {args.pre_roll} s", flush=True)
        for sig in (signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.default_int_handler)
        capture(root, Path(os.environ["OASIS_STATION_READER"]), msg)
    else:
        print(json.dumps(send(root, msg), indent=2))


if __name__ == "__main__":
    main()
