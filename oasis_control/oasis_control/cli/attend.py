################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Management console for Station jobs and explicit foreground recordings."""

from __future__ import annotations

import argparse
import json
import os
import secrets
import select
import shlex
import subprocess
import sys
import time
from collections import deque
from pathlib import Path


def identify(args: list[str]) -> tuple[str, Path]:
    """Retain one key across uncertain replies, including terminal closure."""
    path: Path = Path.home() / ".local/state/oasis/train-console/outstanding.json"
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    key: str = secrets.token_hex(16)
    try:
        with path.open("x") as f:
            json.dump({"key": key, "args": args}, f)
            f.flush()
            os.fsync(f.fileno())
    except FileExistsError:
        previous = json.loads(path.read_bytes())
        if previous["args"] != args:
            raise RuntimeError(
                f"Inspect prior request with train attach {previous['key']}"
            )
        key = previous["key"]
    return key, path


def monitor(command: list[str], identifier: str, path: Path | None) -> None:
    print(f"Station request {identifier}", file=sys.stderr, flush=True)
    start: float = time.monotonic()
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    ) as proc:
        assert proc.stdin and proc.stdout
        committed: bool = False
        terminal: bool = False
        for line in proc.stdout:
            sys.stdout.buffer.write(line)
            sys.stdout.buffer.flush()
            record = json.loads(line)
            if record.get("resident") != identifier:
                raise RuntimeError("Station request identity changed")
            if "challenge" in record:
                if committed or time.monotonic() - start > 100:
                    raise RuntimeError("Expired or duplicate launch challenge")
                committed = True
                record["stamp_ns"] = time.time_ns()
                proc.stdin.write(json.dumps(record).encode() + b"\n")
                proc.stdin.flush()
            if "closed_ns" in record:
                terminal = True
        code: int = proc.wait()
        if (
            terminal
            and path
            and path.exists()
            and json.loads(path.read_bytes())["key"] == identifier
        ):
            path.unlink()
        if not terminal:
            raise RuntimeError(f"Outcome unconfirmed. Use train attach {identifier}")
        raise SystemExit(code)


def main() -> None:
    args: list[str] = sys.argv[1:]
    identifier: str = ""
    path: Path | None = None
    if any(arg.partition("=")[0] == "--foreground" for arg in args):
        raise SystemExit("The --foreground lap mode has been retired")
    if args and args[0] in ("lap", "laps") and "--attended" in args:
        # The standalone Mac installation has no Station package imports
        parser: argparse.ArgumentParser = argparse.ArgumentParser(
            add_help=False, allow_abbrev=False
        )
        mode = parser.add_mutually_exclusive_group()
        mode.add_argument("--resident", action="append")
        mode.add_argument("--research", action="store_true")
        options, _ = parser.parse_known_args(args)
        if options.resident:
            if len(options.resident) != 1 or not options.resident[0]:
                parser.error("Expected one resident request ID")
            identifier = options.resident[0]
        elif not options.research:
            identifier, path = identify(args)
            args = [*args, "--resident", identifier]
    elif args and args[0] == "attach":
        path = Path.home() / ".local/state/oasis/train-console/outstanding.json"
        if len(args) == 1 and path.exists():
            args.append(json.loads(path.read_bytes())["key"])
        if len(args) == 2:
            identifier = args[1]
    remote: str = shlex.join(
        [
            ".local/bin/oasis-agent-run",
            "--emoji",
            "🚉",
            "--label",
            "Station",
            ".local/bin/train",
            *args,
        ]
    )
    command: list[str] = [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=5",
        "oasis-station",
        remote,
    ]
    if identifier:
        monitor(command, identifier, path)
        return
    if "--attended" not in args:
        os.execvp(command[0], command)
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0
    ) as proc:
        assert proc.stdin and proc.stdout
        try:
            # Refuse a delayed SSH setup. Never leave a pulse thread behind
            if (
                not select.select([proc.stdout], [], [], 6)[0]
                or proc.stdout.readline() != b"READY\n"
            ):
                raise RuntimeError("Station did not accept attendance")
            # Use the foreground clock for a 50 ms period. Output readiness
            # may wake us early. Skip missed periods and never replay a pulse.
            # One second plus slack. Sender Unix ns and local monotonic
            # seconds bracketing the pipe write, kept off the output path.
            writes: deque[tuple[int, float, float]] = deque(maxlen=32)
            deadline: float = time.monotonic()
            while proc.poll() is None:
                now: float = time.monotonic()
                if now >= deadline:
                    stamp: int = time.time_ns()
                    proc.stdin.write(f"{stamp}\n".encode())
                    writes.append((stamp, now, time.monotonic()))
                    deadline += 0.05
                    if deadline <= time.monotonic():
                        deadline = time.monotonic() + 0.05
                remaining: float = max(0.0, deadline - time.monotonic())
                if select.select([proc.stdout], [], [], remaining)[0]:
                    data: bytes = os.read(proc.stdout.fileno(), 65536)
                    if not data:
                        break
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()
            code: int = proc.wait(timeout=2)
            if code:
                print(json.dumps({"attendance_writes": list(writes)}), file=sys.stderr)
            sys.exit(code)
        finally:
            original: BaseException | None = sys.exception()
            errors: list[BaseException] = []
            try:
                proc.stdin.close()
            except BaseException as exc:
                errors.append(exc)
            try:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(timeout=2)
                        raise
            except BaseException as exc:
                errors.append(exc)
            if errors:
                if original is None or (
                    isinstance(original, SystemExit) and not original.code
                ):
                    raise BaseExceptionGroup("Console cleanup", errors)
                for error in errors:
                    original.add_note(f"Console cleanup: {error!r}")


if __name__ == "__main__":
    main()
