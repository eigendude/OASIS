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
import hashlib
import json
import os
import secrets
import select
import shlex
import signal
import socket
import subprocess
import sys
import tempfile
import time
from collections import deque
from collections.abc import Iterator
from contextlib import contextmanager
from contextlib import suppress
from pathlib import Path
from types import FrameType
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
        if args[0] in ("drive", "station"):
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
            "falcon",
            "--coordination",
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
        start_new_session=True,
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
        if pending["args"][0] in ("drive", "station"):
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


def cameras(bits: list[int]) -> str:
    labels: dict[int, str] = {1: "Station", 2: "Hallway", 4: "Falcon", 16: "Desk"}
    return "+".join(labels.get(k, str(k)) for k in bits)


def target(preview: dict[str, Any]) -> str:
    if "pulse_ms" in preview:
        return f"{preview['direction']} PWM {preview['pwm']} · one {preview['pulse_ms']} ms withdrawal target · actual electrical duration unknown · direct rest required"
    volts: float | None = preview.get("requested_voltage_v")
    selection: str = f"{volts:g} V → " if volts is not None else ""
    return f"Target {selection}PWM {preview.get('pwm')} ({preview.get('expected_rail_v')} V expected)"


def fixed_status(live: dict[str, Any], preview: dict[str, Any]) -> list[str]:
    leg: str = live.get("leg") or ""
    phase: str = {
        "origin": "Establishing origin",
        "depart": "Departing",
        "hold": "Accelerating",
        "cruise": "Cruising",
        "cross": "Returning",
        "park": "Parking",
    }.get(leg, leg)
    if live.get("phase") != "run":
        phase = live["phase"]
    elif live.get("return_requested") and leg in ("depart", "hold", "cruise"):
        phase = "Returning · park requested"
    count: int | None = live.get("pwm")
    parts: list[str] = [phase, target(preview)]
    if live.get("confirmed_ns") and live.get("programmed") == count:
        parts.append(f"confirmed PWM {count}")
    else:
        parts.append(f"awaiting firmware PWM {count}")
    if leg == "hold":
        parts.append(
            f"step {live['index'] - 1}/{preview['route'].index(preview['pwm']) - 1}"
        )
        if live.get("confirmed_ns"):
            parts.append("300 ms confirmed dwell")
    if live.get("waiting"):
        parts.append(live["waiting"])
    if live.get("departure_cameras"):
        parts.append(f"origin {cameras(live['departure_cameras'])}")
    measured: list[dict[str, Any]] = (live.get("travel") or {}).get("measured", [])
    if live.get("motion"):
        parts.append(
            f"forward {measured[0]['advance_m'] * 1000:.0f} mm on {cameras([measured[0]['camera']])}"
            if measured
            else "Station forward travel verified"
        )
    return parts


def drive_status(live: dict[str, Any], preview: dict[str, Any] | None = None) -> str:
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
    if live.get("transition"):
        parts = [
            live["transition"],
            f"requested {live.get('direction')} · D4 {live.get('firmware_direction')}",
            *parts[1:3],
        ]
    timing: dict[str, Any] = live.get("pulse_timing") or {}
    if timing:
        parts.append(
            f"withdraw target {timing['target_ns'] / 1e6:g} ms, offset {timing['offset_ns'] / 1e6:+.1f} ms, electrical duration unknown"
        )
    fixed: bool = bool(preview and "departure_s" in preview)
    # observed_pwm is the last positive sample. It and confirmed_ns
    # can describe the previous leg after Station has released power.
    stopped: bool = live.get("phase") in ("withdrawal", "idle")
    if stopped:
        timer: int | None = live.get("programmed")
        parts[:2] = [
            live["phase"],
            f"timer PWM {timer}" if timer is not None else "timer unavailable",
        ]
    elif preview and fixed:
        parts = [*fixed_status(live, preview), *parts[2:]]
    if fixed:
        optical: dict[str, Any] = live.get("optical") or {}
        if "joint" in optical:
            parts.append(
                f"J{optical['joint']} · {optical['position_m']:.3f} m · {optical['state']} {optical['age_ns'] / 1e6:.0f} ms"
            )
        elif not optical.get("fault") or optical["fault"] != live.get("waiting"):
            parts.append(optical.get("fault", "Optical position unavailable"))
    advice: dict[str, Any] = live.get("regulation") or {}
    if advice and not stopped:
        optical = advice["optical"]
        parts = [f"target {advice['target']:.3f} m/s", *parts, advice["state"]]
        if "error" in advice:
            j: int = advice["joint"]
            names: str = "+".join(
                name
                for i, name in enumerate(
                    ("Station", "Hallway", "Falcon", "Kinect", "Desk")
                )
                if optical["cameras"] & (1 << i)
            )
            parts.extend(
                [
                    f"{optical['velocity_mps']:.3f} m/s Δ {advice['error']:+.3f}",
                    f"{advice['rear_m']:.3f} m J{j}–J{(j + 1) % 78}",
                    names,
                ]
            )
        if "predicted" in advice:
            parts.append(f"pred {advice['predicted']:.3f} m/s")
        parts.append(f"optical {advice['age_ns'] / 1e6:.0f} ms")
        if advice["saturated"]:
            parts.append("limited")
        if any(optical.get("losses", [])):
            parts.append(f"status/track loss {optical['losses']}")
    travel: dict[str, Any] = live.get("travel") or {}
    if travel and not fixed and not stopped:
        parts.extend(
            [
                f"J{travel['joint']} {travel['rear_m']:.3f} m",
                f"{travel['velocity_mps']:.3f} m/s",
                f"cameras {travel['cameras']}",
                f"request {live.get('pwm')} timer {live.get('programmed')}",
                f"{live.get('remaining_s')} s remaining",
            ]
        )
        if "acceleration_m_s2" in travel:
            parts.append(f"{travel['acceleration_m_s2']:+.2f} m/s²")
        if live.get("gate"):
            parts.append(str(live["gate"]["action"]))
    feed: dict[str, Any] = live.get("feed") or {}
    if (
        not stopped
        and live.get("observed_pwm") is not None
        and (not fixed or live["observed_pwm"] != live.get("programmed"))
    ):
        label: str = (
            "last reverse timer" if live["observed_pwm"] < 0 else "last positive timer"
        )
        parts.append(f"{label} PWM {live['observed_pwm']}")
    if all(
        isinstance(feed.get(k), (int, float))
        for k in ("station", "far", "station_w", "far_w")
    ):
        parts.append(
            f"filtered Station/Far {1000 * feed['station']:.1f}/{1000 * feed['far']:.1f} mA · "
            f"{feed['station_w']:+.3f}/{feed['far_w']:+.3f} W"
        )
    if live.get("elapsed_s") is not None:
        parts.append(f"{live['elapsed_s']:.1f} s elapsed")
    if intervals:
        parts.append(f"last lap {intervals[-1]['duration_ns'] / 1e9:.3f} s")
        if live.get("speed_m_s") is not None:
            parts.append(f"{live['speed_m_s']:.3f} m/s lap average")
    elif live.get("motion") and not fixed and not stopped:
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
    m: dict[str, Any] = live.get("mission") or {}
    if m:
        parts = [
            m["phase"],
            m.get("direction", ""),
            f"PWM {live.get('pwm')}",
            "? V" if volts is None else f"{volts:.2f} V",
        ]
        for name, unit in (
            ("rear_m", "m T0"),
            ("remaining_m", "m remaining"),
            ("velocity_m_s", "m/s"),
            ("predicted_error_m", "m stripe error"),
        ):
            if m.get(name) is not None:
                parts.append(f"{m[name]:+.3f} {unit}")
    return " · ".join(parts)


def admission_clock(preview: dict[str, Any], screen: dict[str, Any]) -> bool:
    # Standalone console. Verify Station clocks, never Mac minus Station.
    audit = preview.get("source_evidence") or {}
    source = screen.get("exposure_ns")
    checked = screen.get("assessed_ns")
    return bool(
        preview.get("admission_ns")
        == screen.get("admission_ns")
        == audit.get("stripe_limit_ns")
        == 225_000_000
        and type(source) is int
        and type(checked) is int
        and (audit.get("image") or {}).get("source") == source
        and 0 < source <= checked <= source + 225_000_000
        and screen.get("observation_age_ms") == (checked - source) / 1e6
    )


def check_contact(preview: dict[str, Any], screen: dict[str, Any]) -> None:
    """Bind a T0 trial to the Mac copy of the same surveyed mapping."""
    path: Path = (
        Path(__file__).resolve().parent / "observer/oasis_control/train/contact.json"
    )
    if (
        not path.exists()
        and "contact_registration" not in preview
        and "registration" not in screen
    ):
        return
    raw: bytes = path.read_bytes()
    key: str = hashlib.sha256(raw).hexdigest()
    mapping: dict[str, Any] = json.loads(raw)
    sample: dict[str, Any] = screen.get("contact") or {}
    s: float | None = sample.get("s_m")
    if not (
        admission_clock(preview, screen)
        and key
        == preview.get("contact_registration")
        == screen.get("registration")
        == sample.get("registration")
        and mapping["survey"] == screen.get("track_survey") == sample.get("survey")
        and mapping["observed_span_m"] == preview.get("contact_span_m")
        and sample.get("status") == "observed"
        and sample.get("supported") is True
        and sample.get("ns") == screen.get("exposure_ns")
        and type(s) is float
        and mapping["observed_span_m"][0] <= s <= mapping["observed_span_m"][1]
        and s * 1000 == screen.get("rear_mm")
    ):
        raise SystemExit("Incompatible Station T0 contact preview")


def optical_program() -> Path:
    return Path(__file__).resolve().parent / "optical"


def show_location(
    record: dict[str, Any], observer: subprocess.Popen[bytes] | None = None
) -> None:
    """Print only evidence bound to this closed request. Never query live on last."""
    owner: dict[str, Any] = record.get("owner") or {}
    if not (
        owner.get("protected")
        or (record.get("drive") or {}).get("speed_m_s")
        or record.get("failure")
        or record.get("outcome") == "failed"
    ):
        return
    start: int = record.get("session", 0)
    stop: int = owner.get("stop_ns", 0)
    end: int = record.get("closed_ns", 0)
    if (
        not all(type(t) is int for t in (start, stop, end))
        or not 0 < start <= stop <= end
    ):
        print("Optical location unavailable · missing withdrawal time", file=sys.stderr)
        return
    path: Path = (
        Path.home() / ".local/state/oasis/train-console/locations" / f"{start}.json"
    )
    identity: dict[str, Any] = {
        "resident": record["resident"],
        "session": start,
        "stop_ns": stop,
        "closed_ns": end,
    }
    report: dict[str, Any]
    if path.is_file():
        report = json.loads(path.read_bytes())
        if report["request"] != identity:
            raise ValueError("Optical record mismatch")
    elif observer is not None:
        payload: bytes = json.dumps([start, stop, end]).encode() + b"\n"
        data, _ = observer.communicate(payload, timeout=1.5)
        if observer.returncode or not data:
            raise ValueError("No optical response")
        report = json.loads(data)
        report["request"] = identity
        if report.get("samples"):
            try:
                path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile("w", dir=path.parent) as f:
                    json.dump(report, f, allow_nan=False)
                    f.flush()
                    os.link(f.name, path)
            except OSError:
                print("Could not archive optical report", file=sys.stderr)
    else:
        print("Optical location unavailable · no matching recording", file=sys.stderr)
        return
    for line in report["lines"]:
        print(line, file=sys.stderr)
    if report.get("samples"):
        print(
            "Optical timing uses host clocks · resting position unverified",
            file=sys.stderr,
        )


@contextmanager
def optical_monitor() -> Iterator[dict[str, Any]]:
    """Keep optical work off the launch challenge and release paths."""
    ticket: dict[str, Any] = {}
    observer: subprocess.Popen[bytes] | None = None
    try:
        with suppress(OSError):
            if optical_program().is_file():
                observer = subprocess.Popen(
                    [str(optical_program())],
                    start_new_session=True,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                )
        yield ticket
    finally:
        try:
            if ticket:
                show_location(ticket, observer)
        except (
            OSError,
            ValueError,
            KeyError,
            TypeError,
            AttributeError,
            subprocess.SubprocessError,
        ):
            print(
                "Optical location unavailable · run train.sh optical-check",
                file=sys.stderr,
            )
        finally:
            if observer is not None:
                with suppress(OSError, subprocess.SubprocessError):
                    try:
                        observer.communicate(timeout=0.3)
                    except subprocess.TimeoutExpired:
                        observer.kill()
                        observer.communicate(timeout=0.5)


def campaign_check(identifier: str, digest: str, *, submit: bool = False) -> None:
    nonce: str = os.environ.get("OASIS_TRAIN_CAMPAIGN_NONCE", "")
    if not nonce:
        return
    root: Path = Path.home() / ".local/state/oasis/train-console"
    state: dict[str, Any] = json.loads((root / "campaign.json").read_bytes())
    stop: Path = root / "campaign.stop"
    if (
        state.get("nonce") != nonce
        or state.get("phase") != "recording"
        or "closed_ns" in state
        or state["plan"]["digest"] != digest
        or time.monotonic() + state["plan"].get("max_s", 0) >= state["expires"]
        or state["stop_ns"] != (stop.stat().st_mtime_ns if stop.exists() else 0)
    ):
        raise RuntimeError("Campaign cancelled, expired or changed")
    os.kill(state["pid"], 0)
    token: Path = root / ("submitted-" + nonce)
    if submit:
        with token.open("x") as f:
            json.dump({"id": state["id"], "key": identifier}, f)
            f.flush()
            os.fsync(f.fileno())
    elif json.loads(token.read_bytes())["key"] != identifier:
        raise RuntimeError("Changed campaign trial")


def recorder_ready(path: Path, identifier: str, digest: str, stage: str) -> None:
    """A recorder may veto one launch. Its reply cannot supply any command."""
    nonce: str = secrets.token_hex(16)
    probe: bytes = f"v1 {stage} {identifier} {digest} {nonce}\n".encode("ascii")
    expected: bytes = b"ready " + probe
    # Initialization runs before submission. The last check must not
    # consume the Station challenge window. Bound the entire read, even
    # when a peer supplies only a partial response.
    limit: float = 12.0 if stage == "prepare" else 0.25
    end: float = time.monotonic() + limit
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
        peer.settimeout(limit)
        peer.connect(str(path))
        peer.sendall(probe)
        response: bytes = b""
        while len(response) < len(expected):
            peer.settimeout(max(0.0, end - time.monotonic()))
            part: bytes = peer.recv(len(expected) - len(response))
            if not part:
                break
            response += part
        if time.monotonic() >= end or response != expected:
            raise RuntimeError(f"Recorder did not confirm {stage}")


class StopKey:
    """Send one ETX on the launch pipe, including a forwarded terminal SIGINT."""

    def __init__(self) -> None:
        self.requested: bool = False
        self.finished: bool = False
        self.channel: int | None = None
        self.sent: bool = False

    def interrupt(self, signum: int, frame: FrameType | None) -> None:
        if self.finished or self.requested:
            return
        self.requested = True
        if self.channel is None:
            with suppress(OSError):
                os.write(
                    2,
                    b"\nInterrupt received. Cancelling before launch or stopping the attached train.\n",
                )
        self.notify()

    def notify(self) -> None:
        # No buffered I/O or subprocess cleanup in the signal handler.
        # The only other input on this pipe is the single launch response.
        if not self.requested or self.sent or self.channel is None:
            return
        self.sent = True
        try:
            os.write(self.channel, b"\x03")
        except OSError:
            message: bytes = b"\nStop delivery unconfirmed. Use B immediately.\n"
        else:
            message = b"\nStopping train. Use B immediately if motion continues.\n"
        with suppress(OSError):
            os.write(2, message)


@contextmanager
def stop_key() -> Iterator[StopKey]:
    key: StopKey = StopKey()
    previous = signal.signal(signal.SIGINT, key.interrupt)
    try:
        yield key
    finally:
        signal.signal(signal.SIGINT, previous)


def monitor(
    command: list[str],
    identifier: str,
    path: Path | None,
    preview: dict[str, object] | None = None,
    recorder: Path | None = None,
) -> None:
    start: float = time.monotonic()
    with stop_key() as key, optical_monitor() as optical, subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, start_new_session=True
    ) as proc:
        assert proc.stdin and proc.stdout
        print(f"Station request {identifier}", file=sys.stderr, flush=True)
        committed: bool = False
        terminal: bool = False
        unverified: bool = False
        for line in proc.stdout:
            record = json.loads(line)
            if record.get("resident") != identifier:
                raise RuntimeError("Station request identity changed")
            if "closed_ns" in record:
                key.finished = True
            elif key.channel is None:
                key.channel = proc.stdin.fileno()
                key.notify()
            if not preview:
                sys.stdout.buffer.write(line)
                sys.stdout.buffer.flush()
            elif record.get("live"):
                print(drive_status(record["live"], preview), flush=True)
            elif record.get("monitor"):
                print(record["monitor"], file=sys.stderr, flush=True)
            if "challenge" in record:
                if key.requested:
                    continue
                if committed or time.monotonic() - start > 100:
                    raise RuntimeError("Expired or duplicate launch challenge")
                if preview and any(
                    record.get(k) != preview[k]
                    for k in ("generation", "digest", "operation")
                ):
                    raise RuntimeError("Cruise preview superseded")
                if recorder is not None:
                    assert preview
                    recorder_ready(
                        recorder, identifier, str(preview["digest"]), "confirm"
                    )
                if preview and recorder:
                    campaign_check(identifier, str(preview["digest"]))
                if key.requested:
                    continue
                committed = True
                record["stamp_ns"] = time.time_ns()
                proc.stdin.write(json.dumps(record).encode() + b"\n")
                proc.stdin.flush()
            if "closed_ns" in record:
                optical.update(record)
                if (
                    record.get("drive", {}).get("station")
                    and record.get("outcome") == "completed"
                    and record.get("parked_mm") is not None
                ):
                    print(
                        f"Parked · stripe {record['parked_mm']:+.1f} mm · error {1000 * record['error_m']:+.1f} mm · {record['corrections']} corrections"
                    )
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
                    (
                        "· nonzero PWM"
                        if record.get("drive", {}).get("pulse_ms")
                        else "· positive PWM"
                    ),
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
        key.finished = True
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
            if key.requested:
                raise SystemExit(
                    f"Stop unverified. Use B immediately. Check train.sh status and train.sh attach {identifier}."
                )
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
        if (
            saved["args"][0] not in ("drive", "station")
            or not isinstance(key, str)
            or not key
        ):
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
            and "-p1-" not in last["operation"]
            and "-j1-" not in last["operation"]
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


def station_summary(report: dict[str, Any]) -> None:
    """Explain both windings, preserving the scope of legacy comparisons."""
    target: str = "registration withheld · historical comparisons only"
    if report.get("bridge_screens"):
        target = "direct contact screen only · return withheld"
    if report.get("target_m") is not None and report.get("window_mm"):
        low, high = report["window_mm"]
        target = f"target {1000 * report['target_m']:+.1f} mm [{low:+.1f}, {high:+.1f}]"
    print(
        f"Station · {report['phase']} · {report.get('motion', 'unresolved')} · {target}"
    )
    if "contact_error_m" in report:
        print(
            f"T0 rear {report['view']['contact']['s_m'] * 1000:.2f} mm · "
            f"study goal {report['reference_m'] * 1000:.1f} mm · "
            f"offset {report['contact_error_m'] * 1000:+.2f} mm · absolute uncertainty unresolved"
        )
        for screen in report["bridge_screens"]:
            interval: list[float] = screen["conditional_mm"]
            support: str = (
                f"{interval[0]:.2f}–{interval[1]:.2f} mm" if interval else "none"
            )
            print(
                f"{screen['direction']} · {screen['requested_pwm']} PWM · "
                f"{screen['requested_ms']} ms sensitivity · conditional starts {support} · "
                f"margin {screen['margin_mm']:+.2f} mm · {screen['limiting']}"
            )
    if origin := report.get("origin"):
        stripe: float | None = origin.get("stripe_m")
        local: str = f" · stripe {stripe * 1000:+.1f} mm" if stripe is not None else ""
        print(
            f"{origin['source']} · rear {origin['rear_m']:.3f} m T0 · allowance {origin['allowance_m'] * 1000:.1f} mm{local}"
        )
    for q in report.get("candidates", []):
        details: str
        if h := q.get("historical"):
            details = (
                f"legacy sensitivity only · final view {h['approach_m']:.3f} m · "
                f"{1000 * h['stop_m']:.1f} mm {h['interval']} · running time {h['travel_s']:.1f} s"
            )
        else:
            details = f"approach {q['approach_m']:.3f} m · stop {q['stop_m'] * 1000:.1f} mm · total {q['seconds']:.1f} s"
        print(f"{q['direction']} · {q['distance_m']:.3f} m · {details}")
        if q["reasons"]:
            print("  " + " · ".join(q["reasons"]))
    if report.get("candidates"):
        print(" → ".join(report["candidates"][0]["primitives"]))
    choice: str = (report.get("selected") or {}).get("direction", "no movement")
    print(f"{choice} · {report.get('blocked') or report['rationale']}")


def main() -> None:
    requested_ns = time.time_ns()
    args: list[str] = sys.argv[1:]
    if args and args[0] in ("preview-campaign", "campaign", "campaign-status"):
        os.execv(
            sys.executable,
            [
                sys.executable,
                "-IBS",
                str(Path(__file__).with_name("campaign.py")),
                *args,
            ],
        )
    if args and args[0] in ("stop", "estop", "park"):
        with suppress(OSError):
            (Path.home() / ".local/state/oasis/train-console/campaign.stop").touch()
    hold_claim: bool = False
    recorder: Path | None = None
    if args and args[0] in ("program", "preview-program"):
        program: argparse.ArgumentParser = argparse.ArgumentParser(allow_abbrev=False)
        program.add_argument("profile", type=Path)
        launch: bool = args[0] == "program"
        if launch:
            program.add_argument("--attended", action="store_true", required=True)
            program.add_argument("--retain-claim", action="store_true")
            program.add_argument("--recorder-socket", type=Path)
        options_profile: argparse.Namespace = program.parse_args(args[1:])
        with options_profile.profile.open("rb") as source:
            content: bytes = source.read(8193)
        if len(content) > 8192:
            program.error("Profile exceeds 8192 bytes")
        payload: str = json.dumps(
            json.loads(content), allow_nan=False, separators=(",", ":")
        )
        args = ["drive" if launch else "preview-drive", "--program", payload]
        if launch:
            args.append("--attended")
            hold_claim = options_profile.retain_claim
            recorder = options_profile.recorder_socket
            if hold_claim != (recorder is not None):
                program.error("Use --retain-claim and --recorder-socket together")
    if args == ["optical-check"]:
        try:
            check: subprocess.CompletedProcess[bytes] = subprocess.run(
                [str(optical_program()), "--check"], timeout=15
            )
        except (OSError, subprocess.SubprocessError) as check_error:
            raise SystemExit(f"Tracker check unavailable. {check_error}") from None
        raise SystemExit(check.returncode)
    if args == ["doctor"]:
        doctor()
    if args == ["cancel-unsubmitted"]:
        outstanding: Path = (
            Path.home() / ".local/state/oasis/train-console/outstanding.json"
        )
        if not outstanding.exists():
            return
        saved: dict[str, Any] = json.loads(outstanding.read_bytes())
        if saved["args"][0] not in ("drive", "station"):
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
    mission: bool = bool(args and args[0] == "station")
    if args and args[0] in ("station", "preview-station") and len(args) != 1:
        raise SystemExit("Station return takes no overrides")
    if args == ["preview-station"]:
        try:
            station_summary(station_read("preview-station"))
        except (
            KeyError,
            OSError,
            TypeError,
            ValueError,
            subprocess.SubprocessError,
        ) as read_error:
            raise SystemExit(f"Station preview unavailable. {read_error}") from None
        return
    if mission:
        args.append("--attended")
    drive: bool = mission or bool(args and args[0] == "drive")
    if drive:
        socket_path: str = os.environ.get("OASIS_TRAIN_SPEED_RECORDER", "")
        local_pulse: bool = any(x.partition("=")[0] == "--pulse-ms" for x in args)
        pulse_socket: str | None = os.environ.get("OASIS_TRAIN_PULSE_RECORDER")
        if pulse_socket is not None and (
            not pulse_socket
            or not local_pulse
            or socket_path
            or "--commissioning" not in args
        ):
            raise SystemExit("Expected one commissioning pulse recorder")
        if not local_pulse and any(
            x.partition("=")[0] == "--commissioning" for x in args
        ):
            raise SystemExit("The matched recorder selects commissioning")
        if socket_path and any(x.partition("=")[0] == "--speed" for x in args):
            args.append("--commissioning")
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
                "preview-station" if mission else "preview-drive",
                *[x for x in args[1:] if x != "--attended"],
            )
        except (OSError, ValueError, subprocess.SubprocessError) as preview_error:
            raise SystemExit(
                f"Station preview failed. {preview_error}. No new dispatch or claim. Live state unknown. Run train.sh doctor."
            ) from None
        if preview.get("ready") is not True:
            raise SystemExit(
                f"Station admission failed. {preview.get('blocked') or 'Cruise unavailable'}. No dispatch, owner, power or new claim. Run train.sh doctor."
            )
        if mission:
            if preview.get("station") is not True:
                raise SystemExit("Incompatible Station return preview")
            if preview.get("phase") == "already parked":
                print(
                    f"Already parked · stripe {float(str(preview['parked_mm'])):+.1f} mm · verified zero and rest · no traction"
                )
                return
            selected = preview.get("selected")
            if (
                not isinstance(selected, dict)
                or selected.get("eligible") is not True
                or selected.get("direction") not in ("forward", "reverse")
            ):
                raise SystemExit("No commissioned Station route")
            route: str = (
                f"drive-station-{selected['direction']}-{'dock' if selected['slow'] else 'run'}"
            )
            if (
                preview.get("operation") != route
                or preview.get("envelope") != selected.get("revision")
                or not preview.get("stop_path")
            ):
                raise SystemExit("Station direction or envelope mismatch")
            args = ["station", "--route", route]
            print(
                f"Station · {selected['direction']} {selected['distance_m']:.3f} m · {preview['rationale']}",
                flush=True,
            )
        if local_pulse or "--reverse" in args:
            direction: str = "reverse" if "--reverse" in args else "forward"
            screen = preview.get("feasibility")
            if (
                preview.get("direction") != direction
                or not preview.get("pulse_ms")
                or preview.get("withdraw_clock") != "monotonic_ns"
                or not isinstance(screen, dict)
                or screen.get("status") != "conditional"
                or bool(preview.get("trial")) != ("--commissioning" in args)
            ):
                raise SystemExit("Incompatible direction or pulse preview")
            check_contact(preview, screen)
            hold_claim = bool(preview.get("trial"))
            if pulse_socket:
                # Reuse the same two veto points as a recorded program.
                # Never translate this request into a speed trial.
                if not preview.get("digest") or not hold_claim:
                    raise SystemExit("Missing recorded pulse identity")
                recorder = Path(pulse_socket)
        if preview.get("entry") and not (recorder and hold_claim):
            raise SystemExit(
                "T0 programs require a matched recorder and retained claim"
            )
        if preview.get("speed_m_s"):
            if socket_path:
                recorder = Path(socket_path)
                hold_claim = True
            if bool(preview.get("trial")) != bool(recorder):
                raise SystemExit("Station trial mismatch")
            if not preview.get("commissioned") and not recorder:
                raise SystemExit("Commissioning requires a matched optical recorder")
            print(
                f"Target {preview['speed_m_s']} m/s · {preview['controller']} · nominal PWM {preview['pwm']} · coast at goal",
                file=sys.stderr,
                flush=True,
            )
        elif not mission:
            print(
                (
                    f"Program {preview['digest']} through PWM {preview['peak']}, "
                    f"{preview['max_s']} s limit, finish {preview['finish']}."
                    if preview.get("program")
                    else f"{target(preview)} · checking fleet and Station before verified zero"
                ),
                file=sys.stderr,
                flush=True,
            )
    if mission or (
        args and args[0] in ("lap", "laps", "drive") and "--attended" in args
    ):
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
                    with stop_key() as pending_stop:
                        for action in ("claim", "check"):
                            coordinate(action, identifier)
                            if pending_stop.requested:
                                raise KeyboardInterrupt
                    if recorder is not None:
                        assert preview
                        recorder_ready(
                            recorder, identifier, str(preview["digest"]), "prepare"
                        )
                        campaign_check(identifier, str(preview["digest"]), submit=True)
                except (
                    subprocess.CalledProcessError,
                    OSError,
                    RuntimeError,
                    KeyboardInterrupt,
                ) as conflict:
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
                    if isinstance(conflict, KeyboardInterrupt):
                        raise SystemExit(130) from None
                    if isinstance(conflict, subprocess.CalledProcessError):
                        raise SystemExit(conflict.returncode) from None
                    raise SystemExit(f"Preflight failed. {conflict}") from None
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
    if args == ["last"]:
        last: subprocess.CompletedProcess[bytes] = subprocess.run(
            command, stdout=subprocess.PIPE
        )
        sys.stdout.buffer.write(last.stdout)
        sys.stdout.buffer.flush()
        if not last.returncode:
            try:
                show_location(json.loads(last.stdout))
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                print(
                    "Optical location unavailable · invalid saved record",
                    file=sys.stderr,
                )
        raise SystemExit(last.returncode)
    if identifier:
        # Bound detection of a dead SSH link without treating it as a stop
        command[1:1] = ["-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2"]
        if preview:
            if hold_claim:
                print(
                    f"Retaining {identifier} through evidence closure. Run train.sh attach afterward.",
                    file=sys.stderr,
                    flush=True,
                )
                monitor(command, identifier, None, preview, recorder)
            else:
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
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
