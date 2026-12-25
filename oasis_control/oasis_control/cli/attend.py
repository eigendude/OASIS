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
import fcntl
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
        if args[0] == "drive":
            raise SystemExit("Outstanding request. Use train.sh attach")
        key = previous["key"]
    return key, path


def check_controller() -> None:
    """Refuse local contention before reserving an ID or contacting the fleet."""
    state: Path = Path.home() / ".local/state/oasis/train-fleet/falcon"
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    # A snapshot only. The subsequent fleet claim still takes the real lock.
    with (state / "maintenance.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print(
                "MacBook maintenance in progress. Drive not started.", file=sys.stderr
            )
            raise SystemExit(75) from None
        if os.path.lexists(state / "train.json"):
            raise SystemExit(
                "MacBook already has a train claim. Check train.sh status."
            )


def coordinate(action: str, identifier: str) -> None:
    helper: Path = Path(__file__).resolve().parent / "train-tools/fleet.py"
    subprocess.run(
        [
            str(Path.home() / ".local/bin/oasis-agent-run"),
            "--emoji",
            "falcon",
            "--label",
            "Train-coordination",
            sys.executable,
            "-IBS",
            str(helper),
            action,
            identifier,
        ],
        check=True,
        stdout=sys.stderr,
    )


def finish_request(path: Path, identifier: str) -> None:
    """Resolve only a matching closed ticket. Never resubmit a drive."""
    # Two short delays allow transient maintenance lock contention to pass.
    # Station rechecks the ticket and idle zero on each closure request.
    for delay in (0, 1, 2):
        if delay:
            time.sleep(delay)
        try:
            pending = json.loads(path.read_bytes())
        except FileNotFoundError:
            return
        if pending["key"] != identifier:
            return
        if pending["args"][0] == "drive":
            try:
                coordinate("close", identifier)
            except subprocess.CalledProcessError as conflict:
                if conflict.returncode == 75 and delay < 2:
                    print(
                        "Fleet busy. Retrying release only.",
                        file=sys.stderr,
                        flush=True,
                    )
                    continue
                print(
                    f"Fleet release unconfirmed for {identifier}. Use train.sh attach.",
                    file=sys.stderr,
                )
                raise SystemExit(conflict.returncode) from None
        if path.exists() and json.loads(path.read_bytes())["key"] == identifier:
            path.unlink()
        return


def monitor(
    command: list[str],
    identifier: str,
    path: Path | None,
    preview: dict[str, object] | None = None,
) -> None:
    print(f"Station request {identifier}", file=sys.stderr, flush=True)
    start: float = time.monotonic()
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    ) as proc:
        assert proc.stdin and proc.stdout
        committed: bool = False
        terminal: bool = False
        unverified: bool = False
        for line in proc.stdout:
            sys.stdout.buffer.write(line)
            sys.stdout.buffer.flush()
            record = json.loads(line)
            if record.get("resident") != identifier:
                raise RuntimeError("Station request identity changed")
            if "challenge" in record:
                if committed or time.monotonic() - start > 100:
                    raise RuntimeError("Expired or duplicate launch challenge")
                if preview and any(
                    record.get(k) != preview[k]
                    for k in ("generation", "digest", "operation")
                ):
                    raise RuntimeError("Cruise preview superseded")
                committed = True
                record["stamp_ns"] = time.time_ns()
                proc.stdin.write(json.dumps(record).encode() + b"\n")
                proc.stdin.flush()
            if "closed_ns" in record:
                terminal = True
                unverified = record.get("booking") == "unresolved" and (
                    not record.get("withdrawn")
                    or bool(record.get("owner", {}).get("journal_error"))
                )
                if record.get("launch") == "not_sent":
                    print(f"Drive not sent. {record['failure']}", file=sys.stderr)
                if unverified:
                    print(
                        f"Drive failed. {record.get('booking_error', 'Withdrawal unverified')}. "
                        "Check train.sh status. Fleet claim retained for review.",
                        file=sys.stderr,
                        flush=True,
                    )
                owner = record.get("owner", {})
                if owner.get("protected"):
                    count = owner.get("lap_count")
                    laps = (
                        f" after {count} lap{'s' if count != 1 else ''}"
                        if type(count) is int
                        else ""
                    )
                    reason = owner.get("reason") or "unspecified"
                    latch = (
                        " E-stop latched at withdrawal." if owner.get("estop") else ""
                    )
                    print(
                        f"Protective stop{laps}. {reason}.{latch}",
                        file=sys.stderr,
                        flush=True,
                    )
        code: int = proc.wait()
        if terminal and path and not unverified:
            finish_request(path, identifier)
        if not terminal:
            raise RuntimeError(f"Outcome unconfirmed. Use train.sh attach {identifier}")
        raise SystemExit(code)


def main() -> None:
    args: list[str] = sys.argv[1:]
    identifier: str = ""
    path: Path | None = None
    if any(arg.partition("=")[0] == "--foreground" for arg in args):
        raise SystemExit("The --foreground lap mode has been retired")
    preview: dict[str, object] | None = None
    drive: bool = bool(args and args[0] == "drive")
    if drive:
        if not (Path(__file__).resolve().parent / "train-tools/fleet.py").is_file():
            raise SystemExit("Install the console with the agents scripts directory")
        if "--attended" not in args or "--research" in args:
            raise SystemExit("Drive requires --attended and ordinary recording")
        if any(x.partition("=")[0] == "--resident" for x in args):
            raise SystemExit("The drive console owns its resident ID")
        pending: Path = (
            Path.home() / ".local/state/oasis/train-console/outstanding.json"
        )
        if pending.exists():
            raise SystemExit("Outstanding request. Use train.sh attach")
        check_controller()
        remote_preview: str = shlex.join(
            [
                ".local/bin/oasis-agent-run",
                "--emoji",
                "🚉",
                "--label",
                "Station",
                ".local/bin/train",
                "preview-drive",
                *[x for x in args[1:] if x != "--attended"],
            ]
        )
        preview = json.loads(
            subprocess.check_output(
                [
                    "ssh",
                    "-T",
                    "-o",
                    "BatchMode=yes",
                    "-o",
                    "ConnectTimeout=5",
                    "oasis-station",
                    remote_preview,
                ]
            )
        )
        print(json.dumps(preview), file=sys.stderr, flush=True)
        if preview.get("ready") is not True:
            raise SystemExit(str(preview.get("blocked") or "Cruise unavailable"))
    if args and args[0] in ("lap", "laps", "drive") and "--attended" in args:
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
            if drive:
                try:
                    coordinate("claim", identifier)
                    coordinate("check", identifier)
                except subprocess.CalledProcessError as conflict:
                    # No launch has been sent. Station must independently
                    # verify idle zero and absence of a ticket before release.
                    try:
                        coordinate("cancel", identifier)
                    except subprocess.CalledProcessError:
                        raise SystemExit(
                            f"Drive not sent. Unresolved fleet claim {identifier}."
                        ) from None
                    if json.loads(path.read_bytes())["key"] == identifier:
                        path.unlink()
                    print("Drive not sent. Fleet claims released.", file=sys.stderr)
                    raise SystemExit(conflict.returncode) from None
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
            *(["--train-owner", identifier] if drive else []),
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
        if preview:
            monitor(command, identifier, path, preview)
        else:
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
