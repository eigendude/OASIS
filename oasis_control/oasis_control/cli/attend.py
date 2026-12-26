################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One foreground SSH connection. The same process supplies all attendance."""

from __future__ import annotations

import json
import os
import select
import shlex
import subprocess
import sys
import time
from collections import deque


def main() -> None:
    args: list[str] = sys.argv[1:]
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
