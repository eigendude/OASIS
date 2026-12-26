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
import tempfile
import time
from collections import deque
from pathlib import Path
from typing import Any


def identify(args: list[str]) -> tuple[str, Path]:
    """Retain one key across uncertain replies, including terminal closure."""
    path: Path = Path.home() / ".local/state/oasis/train-console/outstanding.json"
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    key: str = secrets.token_hex(16)
    try:
        with tempfile.NamedTemporaryFile("w", dir=path.parent) as f:
            json.dump({"key": key, "args": args}, f)
            f.flush()
            os.fsync(f.fileno())
            os.link(f.name, path)
            sync_directory(path)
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


def sync_directory(path: Path) -> None:
    fd: int = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def retire(path: Path, identifier: str) -> bool:
    """Concurrent attaches can retire only the inode they verified."""
    try:
        with path.open() as file:
            fcntl.flock(file, fcntl.LOCK_EX)
            if (
                os.path.samestat(path.stat(), os.fstat(file.fileno()))
                and json.load(file)["key"] == identifier
            ):
                path.unlink()
                sync_directory(path)
                return True
    except FileNotFoundError:
        pass
    return False


def coordinate(action: str, identifier: str) -> None:
    helper: Path = Path(__file__).resolve().parent / "train-tools/fleet.py"
    subprocess.run(
        [
            str(Path.home() / ".local/bin/oasis-agent-run"),
            "--emoji",
            "🚉",
            "--label",
            "Train-coordination",
            sys.executable,
            "-IBS",
            str(helper),
            "--drive",
            action,
            identifier,
        ],
        check=True,
        stdout=sys.stderr,
    )


def finish_request(path: Path, identifier: str) -> bool:
    """Resolve only a matching closed ticket. Never resubmit a drive."""
    # Two short delays allow transient maintenance lock contention to pass.
    # Station rechecks the ticket and idle zero on each closure request.
    for delay in (0, 1, 2):
        if delay:
            time.sleep(delay)
        try:
            pending = json.loads(path.read_bytes())
        except FileNotFoundError:
            return False
        if pending["key"] != identifier:
            return False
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
        return retire(path, identifier)
    return False


def drive_status(live: dict[str, Any]) -> str:
    """Show measured progress and lost diagnostics from this reply alone."""
    count: int = live.get("lap_count") or 0
    intervals: list[dict[str, Any]] = live.get("laps") or []
    volts: float | None = live.get("volts")
    parts: list[str] = [
        live.get("leg") or live["phase"],
        f"PWM {live.get('programmed')}",
        f"{volts:.3f} V" if volts is not None else "unknown V",
        f"{count} lap{'s' if count != 1 else ''}",
    ]
    if live.get("elapsed_s") is not None:
        parts.append(f"{live['elapsed_s']:.1f} s elapsed")
    if intervals:
        parts.append(f"last lap {intervals[-1]['duration_ns'] / 1e9:.3f} s")
        if live.get("speed_m_s") is not None:
            parts.append(f"{live['speed_m_s']:.3f} m/s lap average")
    elif live.get("motion"):
        parts.append("movement confirmed")
    if live.get("camera_live") is False:
        parts.append("camera unavailable")
    if live.get("diagnostic_loss") or live.get("diagnostic_error"):
        parts.append(f"journal degraded ({live.get('diagnostic_loss')} lost)")
    diagnostics: dict[str, Any] = live.get("diagnostics") or {}
    if diagnostics.get("dropped") or diagnostics.get("failed"):
        parts.append(
            f"display totals {diagnostics.get('dropped')} dropped, {diagnostics.get('failed')} failed"
        )
    return " · ".join(parts)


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
            record = json.loads(line)
            if not preview:
                sys.stdout.buffer.write(line)
                sys.stdout.buffer.flush()
            elif record.get("live"):
                print(drive_status(record["live"]), flush=True)
            elif record.get("monitor"):
                print(record["monitor"], file=sys.stderr, flush=True)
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
                owner: dict[str, Any] = record.get("owner", {})
                if record.get("failure"):
                    primary: str = owner.get("reason") or record["failure"]
                    if primary in (
                        "completed",
                        "operator cancellation",
                        "capture client failure",
                    ):
                        primary = record["failure"]
                    print(
                        f"Station {record.get('last_stage', 'request')} failed. {primary}",
                        file=sys.stderr,
                        flush=True,
                    )
                    if record.get("notes"):
                        print("Cleanup", record["notes"], file=sys.stderr)
                elif preview and not owner.get("protected"):
                    reason: str = record.get("stopped") or owner.get("reason") or ""
                    if reason:
                        print(
                            f"Station stopped · {reason}", file=sys.stderr, flush=True
                        )
                never: bool = (
                    record.get("launch") == "not_sent"
                    or record.get("outcome") == "refused"
                )
                print(
                    "Dispatch",
                    record.get("dispatch_attempted", False if never else "unknown"),
                    "· owner accepted",
                    owner.get("owner_accepted", False if never else "unknown"),
                    "· positive PWM",
                    owner.get("positive_pwm", False if never else "unknown"),
                    "· zero verified",
                    record.get("withdrawn", "pending fleet check"),
                    "· Aux",
                    record.get("aux", {}).get("result", "unknown"),
                    file=sys.stderr,
                    flush=True,
                )
                if owner.get("diagnostic_loss") or owner.get("diagnostic_error"):
                    print(
                        "Diagnostics unconfirmed",
                        owner.get("diagnostic_loss"),
                        owner.get("diagnostic_error"),
                        file=sys.stderr,
                    )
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
            if not path.exists() and record.get("operation", "").startswith("drive-"):
                print(
                    "Zero verified. No outstanding request or fleet claim.",
                    (
                        "E-stop latched. Next drive blocked."
                        if owner.get("estop")
                        else "Next drive subject to fresh admission."
                    ),
                    file=sys.stderr,
                )
        if not terminal:
            raise RuntimeError(
                f"SSH monitor ended. Dispatch, owner, power and zero unconfirmed. Keep {identifier}. Use train.sh attach or train.sh cancel-unsubmitted for a missing ticket."
            )
        raise SystemExit(code)


def doctor() -> None:
    """Read each independent blocker even when a peer or Station is down."""
    path: Path = Path.home() / ".local/state/oasis/train-console/outstanding.json"
    blocked: bool = os.path.lexists(path)
    if blocked:
        try:
            print("Outstanding request", path.read_text())
        except (OSError, UnicodeError) as error:
            print("Outstanding request unreadable", error)
    helper: Path = Path(__file__).resolve().parent / "train-tools/fleet.py"
    probe: subprocess.CompletedProcess[bytes] = subprocess.run(
        [sys.executable, "-IBS", str(helper), "--drive", "doctor", "0" * 32]
    )
    blocked |= bool(probe.returncode)
    for action in ("status", "preview-drive --voltage 5"):
        try:
            output: bytes = subprocess.check_output(
                [
                    "ssh",
                    "-T",
                    "-o",
                    "BatchMode=yes",
                    "-o",
                    "ConnectTimeout=5",
                    "oasis-station",
                    ".local/bin/oasis-agent-run --status --emoji 🚉 --label Station .local/bin/train "
                    + action,
                ],
                timeout=15,
            )
            reading: dict[str, Any] = json.loads(output)
            if action == "status":
                print(
                    "Station",
                    json.dumps(
                        {
                            k: reading.get(k)
                            for k in (
                                "phase",
                                "pending",
                                "manual_owner",
                                "autonomous",
                                "endpoint",
                                "programmed",
                                "tap_v",
                                "volts",
                                "ff",
                                "fault",
                                "estop",
                                "electrical_ready",
                                "feed_age",
                                "adc_age",
                                "supervisor",
                                "observer",
                                "camera_age",
                                "resident_available",
                                "diagnostics",
                            )
                        }
                    ),
                )
            else:
                blocked |= reading.get("ready") is not True
                print(
                    "5 V admission",
                    reading.get("blocked") or reading.get("operation"),
                    reading.get("issues", []),
                )
        except (subprocess.SubprocessError, OSError, ValueError) as error:
            print("Station", action, error)
            blocked = True
    print("Blocked or unverified" if blocked else "Ready for fresh admission")
    raise SystemExit(int(blocked))


def station_read(*args: str) -> dict[str, Any]:
    remote = shlex.join(
        [
            ".local/bin/oasis-agent-run",
            "--status",
            "--emoji",
            "🚉",
            "--label",
            "Station",
            ".local/bin/train",
            *args,
        ]
    )
    result = json.loads(
        subprocess.check_output(
            [
                "ssh",
                "-T",
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=5",
                "oasis-station",
                remote,
            ],
            timeout=15,
        )
    )
    if not isinstance(result, dict):
        raise ValueError("Expected Station record")
    return result


def reconcile_drive(path: Path, requested_ns: int) -> None:
    """Only a new explicit drive may follow an already completed stop or park."""
    try:
        saved = json.loads(path.read_bytes())
        key = saved["key"]
        if saved["args"][0] != "drive" or not isinstance(key, str) or not key:
            raise ValueError("Prior request is not a drive")
        last = station_read("last")
        owner = last["owner"]
        stopped = last.get("stopped") == owner["reason"] == "operator cancellation"
        parked = (
            owner["reason"] == "completed"
            and not last.get("stopped")
            and type(last.get("parked_mm")) in (int, float)
        )
        if not (
            last["resident"] == key
            and last["operation"].startswith("drive-")
            and last["stage"] == "closed"
            and last["outcome"] == last["operation_outcome"] == "completed"
            and 0 < last["closed_ns"] < requested_ns
            and last["booking"] == "archived"
            and last["withdrawn"] is True
            and owner["protected"] is False
            and owner["estop"] is False
            and not owner.get("journal_error")
            and not last.get("failure")
            and (stopped or parked)
        ):
            raise ValueError("No matching normal stop or park")
    except (
        OSError,
        ValueError,
        TypeError,
        IndexError,
        KeyError,
        AttributeError,
        subprocess.SubprocessError,
    ):
        raise SystemExit("Outstanding request. Use train.sh attach") from None
    # The summary alone cannot release anything. The coordinator checks the
    # ticket, booking, terminal scan, live idle zero and all participant claims.
    if not finish_request(path, key):
        raise SystemExit("Request changed during closure. Check train.sh doctor.")
    print(f"Verified previous stop and released {key}.", file=sys.stderr, flush=True)


def main() -> None:
    requested_ns = time.time_ns()
    args: list[str] = sys.argv[1:]
    if args == ["doctor"]:
        doctor()
    if args == ["cancel-unsubmitted"]:
        outstanding: Path = (
            Path.home() / ".local/state/oasis/train-console/outstanding.json"
        )
        if not outstanding.exists():
            return
        saved: dict[str, Any] = json.loads(outstanding.read_bytes())
        if saved["args"][0] != "drive":
            raise SystemExit("Outstanding request is not a drive")
        try:
            coordinate("cancel", saved["key"])
        except subprocess.CalledProcessError:
            raise SystemExit(
                "Cancellation unverified. Keep this ID and use train.sh attach."
            ) from None
        retire(outstanding, saved["key"])
        return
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
        if os.path.lexists(pending):
            reconcile_drive(pending, requested_ns)
        try:
            preview = station_read(
                "preview-drive", *[x for x in args[1:] if x != "--attended"]
            )
        except (OSError, ValueError, subprocess.SubprocessError) as preview_error:
            raise SystemExit(
                f"Station preview failed. {preview_error}. No new dispatch or claim. Live state unknown. Run train.sh doctor."
            ) from None
        if preview.get("ready") is not True:
            raise SystemExit(
                f"Station admission failed. {preview.get('blocked') or 'Cruise unavailable'}. No dispatch, owner, power or new claim. Run train.sh doctor."
            )
        print(
            f"Attended drive at PWM {preview.get('pwm')} ({preview.get('expected_rail_v')} V expected).",
            file=sys.stderr,
            flush=True,
        )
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
                    retire(path, identifier)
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
